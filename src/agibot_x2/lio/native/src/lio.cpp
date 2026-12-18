/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

// Port of DLIO's odometry node (src/dlio/odom.cc, commit fc8d183) without ROS or
// PCL. DLIO: Chen, Nemiroff, Lopez, "Direct LiDAR-Inertial Odometry: Lightweight
// LIO with Continuous-Time Motion Correction", ICRA 2023,
// https://github.com/vectr-ucla/direct_lidar_inertial_odometry. MIT license (LICENSE).
// The list of behavior changes is in include/lio/lio.hpp; each is marked
// "PORT CHANGE" below. Function names follow odom.cc so the two can be compared.

#include "lio/lio.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <queue>
#include <utility>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lio {

namespace {

// q (x) [0, w] * dt / 2 added to q: DLIO's first-order quaternion step, written
// out exactly as in odom.cc.
inline Eigen::Quaternionf quatStep(const Eigen::Quaternionf& q, const Eigen::Vector3f& w, double dt) {
  return Eigen::Quaternionf(q.w() - 0.5 * (q.x() * w[0] + q.y() * w[1] + q.z() * w[2]) * dt,
                            q.x() + 0.5 * (q.w() * w[0] - q.z() * w[1] + q.y() * w[2]) * dt,
                            q.y() + 0.5 * (q.z() * w[0] + q.w() * w[1] - q.x() * w[2]) * dt,
                            q.z() + 0.5 * (q.x() * w[1] - q.y() * w[0] + q.w() * w[2]) * dt);
}

// PORT CHANGE (2): pcl::VoxelGrid replacement. One output point per occupied leaf,
// at the centroid of its points; leaves ordered like PCL (x fastest, then y, z).
PointsPtr voxelFilter(const Points& in, double res) {
  auto out = std::make_shared<Points>();
  if (in.empty()) {
    return out;
  }
  const double inv = 1.0 / res;
  int64_t minb[3] = {INT64_MAX, INT64_MAX, INT64_MAX};
  int64_t maxb[3] = {INT64_MIN, INT64_MIN, INT64_MIN};
  std::vector<std::array<int64_t, 3>> ijk(in.size());
  for (size_t i = 0; i < in.size(); i++) {
    for (int d = 0; d < 3; d++) {
      int64_t v = static_cast<int64_t>(std::floor(in[i][d] * inv));
      ijk[i][d] = v;
      minb[d] = std::min(minb[d], v);
      maxb[d] = std::max(maxb[d], v);
    }
  }
  const uint64_t dx = static_cast<uint64_t>(maxb[0] - minb[0] + 1);
  const uint64_t dy = static_cast<uint64_t>(maxb[1] - minb[1] + 1);
  std::vector<std::pair<uint64_t, uint32_t>> keys(in.size());
  for (size_t i = 0; i < in.size(); i++) {
    uint64_t key = static_cast<uint64_t>(ijk[i][0] - minb[0]) + static_cast<uint64_t>(ijk[i][1] - minb[1]) * dx +
                   static_cast<uint64_t>(ijk[i][2] - minb[2]) * dx * dy;
    keys[i] = {key, static_cast<uint32_t>(i)};
  }
  std::sort(keys.begin(), keys.end());
  out->reserve(keys.size() / 4 + 1);
  size_t i = 0;
  while (i < keys.size()) {
    size_t j = i;
    Eigen::Vector4d sum = Eigen::Vector4d::Zero();
    while (j < keys.size() && keys[j].first == keys[i].first) {
      sum += in[keys[j].second].cast<double>();
      j++;
    }
    Eigen::Vector4f c = (sum / static_cast<double>(j - i)).cast<float>();
    c[3] = 1.f;
    out->push_back(c);
    i = j;
  }
  return out;
}

PointsPtr transformPoints(const Points& in, const Eigen::Matrix4f& T) {
  auto out = std::make_shared<Points>(in.size());
  for (size_t i = 0; i < in.size(); i++) {
    (*out)[i] = T * in[i];
  }
  return out;
}

inline double cross2(const Eigen::Vector2d& o, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

}  // namespace

// --------------------------------------------------------------------------
// Construction (OdomNode::OdomNode + getParams)

Lio::Lio(const Params& params) : params_(params) {
#ifdef _OPENMP
  num_threads_ = params_.num_threads > 0 ? params_.num_threads : omp_get_max_threads();
#else
  num_threads_ = 1;
#endif

  imu_R_ = params_.baselink2imu.block<3, 3>(0, 0);
  imu_t_ = params_.baselink2imu.block<3, 1>(0, 3);
  baselink2lidar_T_ = params_.baselink2lidar;

  if (!params_.imu_calibration) {
    state_.b_accel = params_.prior_accel_bias;
    state_.b_gyro = params_.prior_gyro_bias;
    imu_calibrated_ = true;
  } else {
    state_.b_accel.setZero();
    state_.b_gyro.setZero();
    params_.accel_sm = Eigen::Matrix3f::Identity();
    imu_calibrated_ = false;
  }

  keyframe_thresh_dist_ = params_.keyframe_thresh_dist;
  concave_alpha_ = params_.keyframe_thresh_dist;

  gicp_.setNumThreads(num_threads_);
  gicp_.setCorrespondenceRandomness(params_.gicp_k_correspondences);
  gicp_.setMaxCorrespondenceDistance(params_.gicp_max_corr_dist);
  gicp_.setMaximumIterations(params_.gicp_max_iter);
  gicp_.setTransformationEpsilon(params_.gicp_transformation_ep);
  gicp_.setRotationEpsilon(params_.gicp_rotation_ep);
  gicp_.setInitialLambdaFactor(params_.gicp_init_lambda_factor);

  submap_cloud_ = std::make_shared<Points>();
  current_scan_ = std::make_shared<Points>();
  status_.imu_calibrated = imu_calibrated_;
  status_.keyframe_thresh_dist = keyframe_thresh_dist_;
  status_.max_corr_dist = params_.gicp_max_corr_dist;
}

// --------------------------------------------------------------------------
// IMU (callbackImu + transformImu)

void Lio::transformImu(double stamp, Eigen::Vector3f& ang_vel, Eigen::Vector3f& lin_accel) {
  double dt = tf_have_prev_ ? stamp - tf_prev_stamp_ : 0.0;
  tf_prev_stamp_ = stamp;
  if (dt == 0) {
    dt = 1.0 / 200.0;
  }

  // Angular velocity is the same everywhere on a rigid body: only rotate it.
  Eigen::Vector3f ang_vel_cg = imu_R_ * ang_vel;
  if (!tf_have_prev_) {
    tf_ang_vel_cg_prev_ = ang_vel_cg;
    tf_have_prev_ = true;
  }

  // Linear acceleration at base_link: rotate, then add the lever-arm terms.
  Eigen::Vector3f lin_accel_cg = imu_R_ * lin_accel;
  lin_accel_cg = lin_accel_cg + ((ang_vel_cg - tf_ang_vel_cg_prev_) / dt).cross(-imu_t_) +
                 ang_vel_cg.cross(ang_vel_cg.cross(-imu_t_));
  tf_ang_vel_cg_prev_ = ang_vel_cg;

  ang_vel = ang_vel_cg;
  lin_accel = lin_accel_cg;
}

void Lio::add_imu(double stamp, const Eigen::Vector3f& gyro, const Eigen::Vector3f& accel) {
  // PORT CHANGE (5): drop out-of-order and duplicate samples (they would break the
  // time-ordered buffer search).
  if (stamp <= last_imu_stamp_seen_) {
    return;
  }
  // PORT ADDITION (13): a sample that is not a number would make the state one.
  if (!std::isfinite(stamp) || !gyro.allFinite() || !accel.allFinite()) {
    status_.imu_bad++;
    return;
  }
  last_imu_stamp_seen_ = stamp;
  first_imu_received_ = true;

  Eigen::Vector3f ang_vel = gyro;
  Eigen::Vector3f lin_accel = accel;
  transformImu(stamp, ang_vel, lin_accel);

  if (!have_first_imu_stamp_) {
    first_imu_stamp_ = stamp;
    have_first_imu_stamp_ = true;
  }

  // IMU calibration procedure: average for imu_calib_time seconds
  if (!imu_calibrated_) {
    if ((stamp - first_imu_stamp_) < params_.imu_calib_time) {
      calib_num_samples_++;
      calib_gyro_avg_ += ang_vel;
      calib_accel_avg_ += lin_accel;
    } else {
      Eigen::Vector3f gyro_avg = Eigen::Vector3f::Zero();
      Eigen::Vector3f accel_avg = Eigen::Vector3f(0.f, 0.f, static_cast<float>(params_.gravity));
      if (calib_num_samples_ > 0) {
        gyro_avg = calib_gyro_avg_ / calib_num_samples_;
        accel_avg = calib_accel_avg_ / calib_num_samples_;
      }

      Eigen::Vector3f grav_vec(0.f, 0.f, static_cast<float>(params_.gravity));

      if (params_.gravity_align) {
        // Estimate gravity vector - only approximate if biases have not been pre-calibrated
        grav_vec = (accel_avg - state_.b_accel).normalized() * std::abs(params_.gravity);
        Eigen::Quaternionf grav_q =
            Eigen::Quaternionf::FromTwoVectors(grav_vec, Eigen::Vector3f(0.f, 0.f, params_.gravity));

        // set gravity aligned orientation
        state_.q = grav_q;
        T_.block<3, 3>(0, 0) = state_.q.toRotationMatrix();
        lidarPose_.q = state_.q;
        q_start_ = state_.q;
      }

      if (params_.calibrate_accel) {
        // subtract gravity from avg accel to get bias
        state_.b_accel = accel_avg - grav_vec;
      }

      if (params_.calibrate_gyro) {
        state_.b_gyro = gyro_avg;
      }

      imu_calibrated_ = true;
      status_.imu_calibrated = true;
    }
    status_.gyro_bias = state_.b_gyro;
    status_.accel_bias = state_.b_accel;
    return;
  }

  double dt = have_prev_imu_stamp_ ? stamp - prev_imu_stamp_ : 1.0 / 200.0;
  if (dt == 0) {
    dt = 1.0 / 200.0;
  }
  have_prev_imu_stamp_ = true;

  // Apply the calibrated bias to the new IMU measurements
  imu_meas_.stamp = stamp;
  imu_meas_.dt = dt;
  prev_imu_stamp_ = stamp;
  imu_meas_.lin_accel = (params_.accel_sm * lin_accel) - state_.b_accel;
  imu_meas_.ang_vel = ang_vel - state_.b_gyro;

  // Store calibrated IMU measurements for integration later (oldest first).
  imu_buffer_.push_back(imu_meas_);
  while (static_cast<int>(imu_buffer_.size()) > params_.imu_buffer_size) {
    imu_buffer_.pop_front();
  }
  status_.imu_samples++;

  // PORT ADDITION (12): a sample that comes after a gap is not applied over the gap.
  const bool after_gap = params_.imu_max_dt > 0 && dt > params_.imu_max_dt;
  if (after_gap) {
    status_.imu_gaps++;
  }

  if (first_opt_done_) {
    if (after_gap) {
      state_stamp_ = stamp;
    } else {
      // Geometric Observer: Propagate State
      propagateState(imu_meas_);
      // PORT ADDITION (13): the state can run away between sweeps too.
      if (runaway(stamp)) {
        recover(prev_scan_stamp_);
      }
    }
  }
}

// --------------------------------------------------------------------------
// Lidar (callbackPointCloud + getScanFromROS)

bool Lio::add_cloud(double t_first_point, const float* xyz, const float* rel_times, size_t n) {
  auto tic = std::chrono::steady_clock::now();
  status_.frames++;

  // getScanFromROS: remove NaNs, then pcl::CropBox with setNegative(true): drop
  // points inside the cube [-crop_size, crop_size]^3 around the lidar.
  original_scan_.clear();
  original_times_.clear();
  original_scan_.reserve(n);
  original_times_.reserve(n);
  const float c = static_cast<float>(params_.crop_size);
  for (size_t i = 0; i < n; i++) {
    const float x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    if (c > 0.f && x >= -c && x <= c && y >= -c && y <= c && z >= -c && z <= c) {
      continue;
    }
    original_scan_.emplace_back(x, y, z, 1.f);
    original_times_.push_back(rel_times ? rel_times[i] : 0.f);
  }
  scan_header_stamp_ = t_first_point;
  status_.raw_points = static_cast<int>(original_scan_.size());

  if (original_scan_.empty()) {
    status_.skipped_few_points++;
    return false;
  }

  // Preprocess points
  stale_ = false;
  preprocessPoints();
  if (stale_) {
    status_.skipped_stale++;
    return false;
  }

  if (!first_valid_scan_) {
    status_.skipped_no_imu++;
    return false;
  }

  status_.source_points = static_cast<int>(current_scan_->size());
  if (static_cast<int>(current_scan_->size()) <= params_.gicp_min_num_points) {
    status_.skipped_few_points++;
    return false;
  }

  // PORT CHANGE (4): metrics in-line (DLIO: detached thread).
  computeMetrics();

  // Set Adaptive Parameters
  if (params_.adaptive) {
    setAdaptiveParams();
  }

  // Set new frame as input source
  setInputSource();

  // Set initial frame as first keyframe
  if (keyframes_.empty()) {
    initializeInputTarget();
    buildKeyframesAndSubmap(state_);
    status_.initialized = true;
    status_.keyframes = static_cast<int>(keyframes_.size());
    checkpoint();
    return false;
  }

  // Get the next pose via IMU + S2M + GEO
  getNextPose();

  // PORT ADDITION (13): a pose the robot cannot have reached is undone, before this
  // sweep can become a keyframe.
  if (runaway(scan_stamp_)) {
    recover(scan_stamp_);
    status_.keyframes = static_cast<int>(keyframes_.size());
    status_.submap_keyframes = static_cast<int>(submap_kf_idx_prev_.size());
    status_.submap_points = submap_cloud_ ? static_cast<int>(submap_cloud_->size()) : 0;
    return false;
  }

  // Update current keyframe poses and map
  updateKeyframes();

  // PORT CHANGE (4): build keyframes and submap synchronously (DLIO: std::async,
  // used by the next scan if finished).
  buildKeyframesAndSubmap(state_);

  // Update time stamps
  prev_scan_stamp_ = scan_stamp_;

  first_opt_done_ = true;

  auto toc = std::chrono::steady_clock::now();
  double ms = std::chrono::duration<double, std::milli>(toc - tic).count();
  status_.registered++;
  status_.last_ms = ms;
  status_.total_ms += ms;
  status_.last_fitness = gicp_.fitness();
  status_.last_iterations = gicp_.iterations();
  status_.last_correspondences = gicp_.numCorrespondences();
  status_.last_converged = gicp_.hasConverged();
  status_.keyframes = static_cast<int>(keyframes_.size());
  status_.submap_keyframes = static_cast<int>(submap_kf_idx_prev_.size());
  status_.submap_points = submap_cloud_ ? static_cast<int>(submap_cloud_->size()) : 0;
  status_.keyframe_thresh_dist = keyframe_thresh_dist_;
  status_.max_corr_dist = gicp_.maxCorrespondenceDistance();
  status_.gyro_bias = state_.b_gyro;
  status_.accel_bias = state_.b_accel;
  checkpoint();
  return true;
}

void Lio::preprocessPoints() {
  // Deskew the original scan
  if (params_.deskew) {
    deskewPointcloud();
    if (!first_valid_scan_) {
      return;
    }
  } else {
    // PORT CHANGE (7): scan stamp = median point time, as in the deskew path.
    std::vector<float> ts(original_times_);
    float tmin = *std::min_element(ts.begin(), ts.end());
    std::nth_element(ts.begin(), ts.begin() + ts.size() / 2, ts.end());
    scan_stamp_ = scan_header_stamp_ + (ts[ts.size() / 2] - tmin);
    if (!keyframes_.empty() && scan_stamp_ <= prev_scan_stamp_) {
      stale_ = true;  // PORT CHANGE (5): repeated or out-of-order sweep
      return;
    }

    // don't process scans until IMU data is present
    if (!first_valid_scan_) {
      if (imu_buffer_.empty() || scan_stamp_ <= imu_buffer_.front().stamp) {
        return;
      }
      first_valid_scan_ = true;
      T_prior_ = T_;  // assume no motion for the first scan
    } else {
      // IMU prior for second scan onwards
      Frames frames = integrateImu(prev_scan_stamp_, lidarPose_.q, lidarPose_.p, geo_prev_vel_, {scan_stamp_});
      if (!frames.empty()) {
        T_prior_ = frames.back();
      } else {
        status_.bad_time_sync++;
        T_prior_ = T_;
      }
    }
    deskewed_scan_ = transformPoints(original_scan_, T_prior_ * baselink2lidar_T_);
    deskew_status_ = false;
  }

  // Voxel Grid Filter
  if (params_.voxelize) {
    current_scan_ = voxelFilter(*deskewed_scan_, params_.voxel_res);
  } else {
    current_scan_ = deskewed_scan_;
  }
}

void Lio::deskewPointcloud() {
  const size_t n = original_scan_.size();

  // sort points by timestamp (stable sort: deterministic order within a timestamp)
  std::vector<uint32_t> order(n);
  std::iota(order.begin(), order.end(), 0u);
  std::stable_sort(order.begin(), order.end(),
                   [this](uint32_t a, uint32_t b) { return original_times_[a] < original_times_[b]; });

  auto deskewed = std::make_shared<Points>(n);
  for (size_t i = 0; i < n; i++) {
    (*deskewed)[i] = original_scan_[order[i]];
  }

  // Unique timestamps and the index of the first point with each one. Point
  // times are shifted so the first point is at the header stamp (DLIO's
  // computeTimeOffset = true; PORT CHANGE (7)).
  const float t_first = original_times_[order[0]];
  std::vector<double> timestamps;
  std::vector<int> unique_time_indices;
  for (size_t i = 0; i < n; i++) {
    float t = original_times_[order[i]];
    if (i == 0 || t != original_times_[order[i - 1]]) {
      timestamps.push_back(scan_header_stamp_ + static_cast<double>(t - t_first));
      unique_time_indices.push_back(static_cast<int>(i));
    }
  }
  unique_time_indices.push_back(static_cast<int>(n));

  int median_pt_index = static_cast<int>(timestamps.size() / 2);
  scan_stamp_ = timestamps[median_pt_index];  // timestamp of the median point

  // PORT CHANGE (5): a sweep that starts before the previous sweep's median
  // time (a repeated delivery, or out of order) is skipped; DLIO would report a
  // bad time sync, skip deskew and register it again.
  if (!keyframes_.empty() && timestamps.front() < prev_scan_stamp_) {
    stale_ = true;
    return;
  }

  // don't process scans until IMU data is present
  if (!first_valid_scan_) {
    if (imu_buffer_.empty() || scan_stamp_ <= imu_buffer_.front().stamp) {
      return;
    }
    first_valid_scan_ = true;
    T_prior_ = T_;  // assume no motion for the first scan
    deskewed_scan_ = transformPoints(*deskewed, T_prior_ * baselink2lidar_T_);
    deskew_status_ = true;
    return;
  }

  // IMU prior & deskewing for second scan onwards
  Frames frames = integrateImu(prev_scan_stamp_, lidarPose_.q, lidarPose_.p, geo_prev_vel_, timestamps);

  // if there are no frames between the start and end of the sweep
  // that probably means that there's a sync issue
  if (frames.size() != timestamps.size()) {
    status_.bad_time_sync++;
    T_prior_ = T_;
    deskewed_scan_ = transformPoints(*deskewed, T_prior_ * baselink2lidar_T_);
    deskew_status_ = false;
    return;
  }

  // update prior to be the estimated pose at the median time of the scan
  T_prior_ = frames[median_pt_index];

#pragma omp parallel for num_threads(num_threads_)
  for (int i = 0; i < static_cast<int>(timestamps.size()); i++) {
    Eigen::Matrix4f T = frames[i] * baselink2lidar_T_;
    // transform point to world frame
    for (int k = unique_time_indices[i]; k < unique_time_indices[i + 1]; k++) {
      auto& pt = (*deskewed)[k];
      pt[3] = 1.f;
      pt = T * pt;
    }
  }

  deskewed_scan_ = deskewed;
  deskew_status_ = true;
}

void Lio::initializeInputTarget() {
  prev_scan_stamp_ = scan_stamp_;

  // keep history of keyframes
  addKeyframe();
}

void Lio::addKeyframe() {
  keyframes_.push_back(Keyframe{lidarPose_, current_scan_, gicp_.getSourceCovariances(), T_corr_});
  keyframes_.back().seq = ++keyframe_seq_;
}

void Lio::setInputSource() {
  gicp_.setInputSource(current_scan_);
  gicp_.calculateSourceCovariances();
}

void Lio::getNextPose() {
  // PORT CHANGE (4): the submap is always ready here.
  if (submap_hasChanged_) {
    // Set the current global submap as the target cloud, with its kdtree and normals
    gicp_.registerInputTarget(submap_cloud_);
    gicp_.setTargetKdTree(submap_kdtree_);
    gicp_.setTargetCovariances(submap_normals_);
    submap_hasChanged_ = false;
  }

  // Align with current submap with global IMU transformation as initial guess
  gicp_.align();

  // Get final transformation in global frame
  T_corr_ = gicp_.getFinalTransformation();  // "correction" transformation
  T_ = T_corr_ * T_prior_;

  // Update next global pose
  // Both source and target clouds are in the global frame now, so transformation is global
  propagateGICP();

  // Geometric observer update
  updateState();
}

// DLIO walks a newest-first circular buffer with reverse iterators; this returns
// the same samples oldest first: the newest sample before start_time through the
// first sample at or after end_time.
bool Lio::imuMeasFromTimeRange(double start_time, double end_time, std::vector<ImuMeas>& out) {
  out.clear();
  if (imu_buffer_.empty()) {
    return false;
  }
  auto by_stamp = [](const ImuMeas& m, double t) { return m.stamp < t; };

  auto it_b = std::lower_bound(imu_buffer_.begin(), imu_buffer_.end(), start_time, by_stamp);
  if (it_b == imu_buffer_.begin()) {
    // not enough IMU measurements
    return false;
  }
  --it_b;  // newest sample with stamp < start_time

  // PORT ADDITION (12): no integrating across a gap in the samples.
  const double max_dt = params_.imu_max_dt;
  auto has_gap = [max_dt](const std::vector<ImuMeas>& v) {
    if (max_dt <= 0) return false;
    for (size_t k = 1; k < v.size(); k++) {
      if (v[k].dt > max_dt) return true;
    }
    return false;
  };

  auto it_e = std::lower_bound(imu_buffer_.begin(), imu_buffer_.end(), end_time, by_stamp);
  if (it_e != imu_buffer_.end()) {
    out.assign(it_b, it_e + 1);
    return out.size() >= 2 && !has_gap(out);
  }

  // PORT CHANGE (5): DLIO waits here for IMU data past end_time. We cannot wait,
  // so hold the newest sample constant up to end_time.
  if (!params_.imu_extrapolate) {
    return false;
  }
  out.assign(it_b, imu_buffer_.end());
  ImuMeas last = out.back();
  ImuMeas synth = last;
  synth.stamp = end_time;
  synth.dt = end_time - last.stamp;
  if (synth.dt > 0) {
    out.push_back(synth);
  }
  status_.imu_extrapolated++;
  return out.size() >= 2 && !has_gap(out);
}

Lio::Frames Lio::integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init,
                              Eigen::Vector3f v_init, const std::vector<double>& sorted_timestamps) {
  const Frames empty;

  if (sorted_timestamps.empty() || start_time > sorted_timestamps.front()) {
    // invalid input, return empty vector
    return empty;
  }

  std::vector<ImuMeas> meas;
  if (!imuMeasFromTimeRange(start_time, sorted_timestamps.back(), meas)) {
    // not enough IMU measurements, return empty vector
    return empty;
  }

  // Backwards integration to find pose at first IMU sample
  const ImuMeas& f1 = meas[0];
  const ImuMeas& f2 = meas[1];

  // Time between first two IMU samples
  double dt = f2.dt;

  // Time between first IMU sample and start_time
  double idt = start_time - f1.stamp;

  // Angular acceleration between first two IMU samples
  Eigen::Vector3f alpha_dt = f2.ang_vel - f1.ang_vel;
  Eigen::Vector3f alpha = alpha_dt / dt;

  // Average angular velocity (reversed) between first IMU sample and start_time
  Eigen::Vector3f omega_i = -(f1.ang_vel + 0.5 * alpha * idt);

  // Set q_init to orientation at first IMU sample
  q_init = quatStep(q_init, omega_i, idt);
  q_init.normalize();

  // Average angular velocity between first two IMU samples
  Eigen::Vector3f omega = f1.ang_vel + 0.5 * alpha_dt;

  // Orientation at second IMU sample
  Eigen::Quaternionf q2 = quatStep(q_init, omega, dt);
  q2.normalize();

  // Acceleration at first IMU sample
  Eigen::Vector3f a1 = q_init._transformVector(f1.lin_accel);
  a1[2] -= params_.gravity;

  // Acceleration at second IMU sample
  Eigen::Vector3f a2 = q2._transformVector(f2.lin_accel);
  a2[2] -= params_.gravity;

  // Jerk between first two IMU samples
  Eigen::Vector3f j = (a2 - a1) / dt;

  // Set v_init to velocity at first IMU sample (go backwards from start_time)
  v_init -= a1 * idt + 0.5 * j * idt * idt;

  // Set p_init to position at first IMU sample (go backwards from start_time)
  p_init -= v_init * idt + 0.5 * a1 * idt * idt + (1 / 6.) * j * idt * idt * idt;

  return integrateImuInternal(q_init, p_init, v_init, sorted_timestamps, meas);
}

Lio::Frames Lio::integrateImuInternal(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                                      const std::vector<double>& sorted_timestamps,
                                      const std::vector<ImuMeas>& meas) {
  Frames imu_se3;
  imu_se3.reserve(sorted_timestamps.size());

  // Initialization
  Eigen::Quaternionf q = q_init;
  Eigen::Vector3f p = p_init;
  Eigen::Vector3f v = v_init;
  Eigen::Vector3f a = q._transformVector(meas[0].lin_accel);
  a[2] -= params_.gravity;

  // Iterate over IMU measurements and timestamps
  auto stamp_it = sorted_timestamps.begin();

  for (size_t k = 1; k < meas.size(); k++) {
    const ImuMeas& f0 = meas[k - 1];
    const ImuMeas& f = meas[k];

    // Time between IMU samples
    double dt = f.dt;

    // Angular acceleration
    Eigen::Vector3f alpha_dt = f.ang_vel - f0.ang_vel;
    Eigen::Vector3f alpha = alpha_dt / dt;

    // Average angular velocity
    Eigen::Vector3f omega = f0.ang_vel + 0.5 * alpha_dt;

    // Orientation
    const Eigen::Quaternionf q0 = q;
    q = quatStep(q, omega, dt);
    q.normalize();

    // Acceleration
    Eigen::Vector3f a0 = a;
    a = q._transformVector(f.lin_accel);
    a[2] -= params_.gravity;

    // Jerk
    Eigen::Vector3f j_dt = a - a0;
    Eigen::Vector3f j = j_dt / dt;

    // Interpolate for given timestamps
    while (stamp_it != sorted_timestamps.end() && *stamp_it <= f.stamp) {
      // Time between previous IMU sample and given timestamp
      double idt = *stamp_it - f0.stamp;

      // Average angular velocity
      Eigen::Vector3f omega_i = f0.ang_vel + 0.5 * alpha * idt;

      // Orientation. PORT CHANGE (6): DLIO steps from q, which is already at
      // f.stamp; we step from q0 (at f0.stamp) unless dlio_exact_interp.
      Eigen::Quaternionf q_i = quatStep(params_.dlio_exact_interp ? q : q0, omega_i, idt);
      q_i.normalize();

      // Position
      Eigen::Vector3f p_i = p + v * idt + 0.5 * a0 * idt * idt + (1 / 6.) * j * idt * idt * idt;

      // Transformation
      Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
      T.block<3, 3>(0, 0) = q_i.toRotationMatrix();
      T.block<3, 1>(0, 3) = p_i;

      imu_se3.push_back(T);

      stamp_it++;
    }

    // Position
    p += v * dt + 0.5 * a0 * dt * dt + (1 / 6.) * j_dt * dt * dt;

    // Velocity
    v += a0 * dt + 0.5 * j_dt * dt;
  }

  return imu_se3;
}

void Lio::propagateGICP() {
  lidarPose_.p << T_(0, 3), T_(1, 3), T_(2, 3);

  Eigen::Matrix3f rotSO3 = T_.block<3, 3>(0, 0);
  Eigen::Quaternionf q(rotSO3);

  // Normalize quaternion
  q.normalize();
  lidarPose_.q = q;
}

void Lio::propagateState(const ImuMeas& m) {
  double dt = m.dt;

  Eigen::Quaternionf qhat = state_.q, omega;
  Eigen::Vector3f world_accel;

  // Transform accel from body to world frame
  world_accel = qhat._transformVector(m.lin_accel);

  // Accel propagation
  state_.p[0] += state_.v_lin_w[0] * dt + 0.5 * dt * dt * world_accel[0];
  state_.p[1] += state_.v_lin_w[1] * dt + 0.5 * dt * dt * world_accel[1];
  state_.p[2] += state_.v_lin_w[2] * dt + 0.5 * dt * dt * (world_accel[2] - params_.gravity);

  state_.v_lin_w[0] += world_accel[0] * dt;
  state_.v_lin_w[1] += world_accel[1] * dt;
  state_.v_lin_w[2] += (world_accel[2] - params_.gravity) * dt;
  state_.v_lin_b = state_.q.toRotationMatrix().inverse() * state_.v_lin_w;

  // Gyro propagation
  omega.w() = 0;
  omega.vec() = m.ang_vel;
  Eigen::Quaternionf tmp = qhat * omega;
  state_.q.w() += 0.5 * dt * tmp.w();
  state_.q.vec() += 0.5 * dt * tmp.vec();

  // Ensure quaternion is properly normalized
  state_.q.normalize();

  state_.v_ang_b = m.ang_vel;
  state_.v_ang_w = state_.q.toRotationMatrix() * state_.v_ang_b;
  state_stamp_ = m.stamp;
}

void Lio::updateState() {
  Eigen::Vector3f pin = lidarPose_.p;
  Eigen::Quaternionf qin = lidarPose_.q;
  double dt = scan_stamp_ - prev_scan_stamp_;

  Eigen::Quaternionf qe, qhat, qcorr;
  qhat = state_.q;

  // Construct error quaternion
  qe = qhat.conjugate() * qin;

  double sgn = 1.;
  if (qe.w() < 0) {
    sgn = -1;
  }

  // Construct quaternion correction
  qcorr.w() = 1 - std::abs(qe.w());
  qcorr.vec() = sgn * qe.vec();
  qcorr = qhat * qcorr;

  Eigen::Vector3f err = pin - state_.p;
  Eigen::Vector3f err_body;

  err_body = qhat.conjugate()._transformVector(err);

  double abias_max = params_.geo_abias_max;
  double gbias_max = params_.geo_gbias_max;

  // PORT CHANGE (11): each correction is gain * dt * error. Bounded, a late sweep
  // moves the position and the orientation at most onto the registration, the
  // velocity by at most half of error / dt, and the biases as for a sweep
  // geo_bias_max_dt late. Position and velocity errors then shrink by 0.7 to 0.8 a
  // sweep whatever its lateness, as they do in DLIO at 0.1 s; unbounded they grow
  // from 0.4 s on. For sweeps up to 0.2 s apart these are DLIO's own factors.
  double kp = dt * params_.geo_Kp;
  double kv = dt * params_.geo_Kv;
  double kq = dt * params_.geo_Kq;
  double dt_b = dt;
  if (params_.geo_bounded) {
    kp = std::min(kp, 1.0);
    kq = std::min(kq, 1.0);
    if (dt > 0) {
      kv = std::min(kv, 0.5 / dt);
    }
    if (params_.geo_bias_max_dt > 0) {
      dt_b = std::min(dt, params_.geo_bias_max_dt);
    }
  }

  // Update accel bias
  state_.b_accel -= dt_b * params_.geo_Kab * err_body;
  state_.b_accel = state_.b_accel.array().min(abias_max).max(-abias_max);

  // Update gyro bias
  state_.b_gyro[0] -= dt_b * params_.geo_Kgb * qe.w() * qe.x();
  state_.b_gyro[1] -= dt_b * params_.geo_Kgb * qe.w() * qe.y();
  state_.b_gyro[2] -= dt_b * params_.geo_Kgb * qe.w() * qe.z();
  state_.b_gyro = state_.b_gyro.array().min(gbias_max).max(-gbias_max);

  // Update state
  state_.p += kp * err;
  state_.v_lin_w += kv * err;

  state_.q.w() += kq * qcorr.w();
  state_.q.x() += kq * qcorr.x();
  state_.q.y() += kq * qcorr.y();
  state_.q.z() += kq * qcorr.z();
  state_.q.normalize();

  // store previous pose, orientation, and velocity
  geo_prev_p_ = state_.p;
  geo_prev_q_ = state_.q;
  geo_prev_vel_ = state_.v_lin_w;
}

// --------------------------------------------------------------------------
// Metrics and adaptive parameters

void Lio::computeMetrics() {
  // computeSpaciousness. PORT CHANGE (8): horizontal range in base_link axes.
  const Eigen::Matrix3f R = baselink2lidar_T_.block<3, 3>(0, 0);
  std::vector<float> ds(original_scan_.size());
  for (size_t i = 0; i < original_scan_.size(); i++) {
    Eigen::Vector3f pb = R * original_scan_[i].head<3>();
    ds[i] = std::sqrt(pb.x() * pb.x() + pb.y() * pb.y());
  }
  std::nth_element(ds.begin(), ds.begin() + ds.size() / 2, ds.end());
  float median_curr = ds[ds.size() / 2];
  if (!have_spaciousness_) {
    spaciousness_prev_ = median_curr;
    have_spaciousness_ = true;
  }
  float median_lpf = 0.95f * spaciousness_prev_ + 0.05f * median_curr;
  spaciousness_prev_ = median_lpf;
  spaciousness_ = median_lpf;

  // computeDensity
  float density = first_opt_done_ ? gicp_.source_density_ : 0.f;
  if (!have_density_) {
    density_prev_ = density;
    have_density_ = true;
  }
  float density_lpf = 0.95f * density_prev_ + 0.05f * density;
  density_prev_ = density_lpf;
  density_ = density_lpf;
}

void Lio::setAdaptiveParams() {
  // Spaciousness
  float sp = spaciousness_;
  if (sp < 0.5) { sp = 0.5; }
  if (sp > 5.0) { sp = 5.0; }
  keyframe_thresh_dist_ = sp;

  // Density
  const double mcd = params_.gicp_max_corr_dist;
  float den = density_;
  if (den < 0.5 * mcd) { den = 0.5 * mcd; }
  if (den > 2.0 * mcd) { den = 2.0 * mcd; }
  if (sp < 5.0) { den = 0.5 * mcd; }
  if (sp > 5.0) { den = 2.0 * mcd; }
  gicp_.setMaxCorrespondenceDistance(den);

  // Concave hull alpha
  concave_alpha_ = keyframe_thresh_dist_;
}

// --------------------------------------------------------------------------
// Keyframes and submap

void Lio::updateKeyframes() {
  // calculate difference in pose and rotation to all poses in trajectory
  float closest_d = std::numeric_limits<float>::infinity();
  int closest_idx = 0;
  int keyframes_idx = 0;
  int num_nearby = 0;

  for (const auto& k : keyframes_) {
    // calculate distance between current pose and pose in keyframes
    float delta_d = (state_.p - k.pose.p).norm();

    // count the number nearby current pose
    if (delta_d <= keyframe_thresh_dist_ * 1.5) {
      ++num_nearby;
    }

    // store into variable
    if (delta_d < closest_d) {
      closest_d = delta_d;
      closest_idx = keyframes_idx;
    }
    keyframes_idx++;
  }

  // get closest pose and corresponding rotation
  Eigen::Vector3f closest_pose = keyframes_[closest_idx].pose.p;
  Eigen::Quaternionf closest_pose_r = keyframes_[closest_idx].pose.q;

  // calculate distance between current pose and closest pose from above
  float dd = (state_.p - closest_pose).norm();

  // calculate difference in orientation using SLERP
  Eigen::Quaternionf dq;
  if (state_.q.dot(closest_pose_r) < 0.) {
    Eigen::Quaternionf lq = closest_pose_r;
    lq.w() *= -1.;
    lq.x() *= -1.;
    lq.y() *= -1.;
    lq.z() *= -1.;
    dq = state_.q * lq.inverse();
  } else {
    dq = state_.q * closest_pose_r.inverse();
  }

  double theta_rad = 2. * std::atan2(std::sqrt(dq.x() * dq.x() + dq.y() * dq.y() + dq.z() * dq.z()), dq.w());
  double theta_deg = theta_rad * (180.0 / M_PI);

  // update keyframes
  bool newKeyframe = false;

  if (std::abs(dd) > keyframe_thresh_dist_ || std::abs(theta_deg) > params_.keyframe_thresh_rot) {
    newKeyframe = true;
  }

  if (std::abs(dd) <= keyframe_thresh_dist_) {
    newKeyframe = false;
  }

  if (std::abs(dd) <= keyframe_thresh_dist_ && std::abs(theta_deg) > params_.keyframe_thresh_rot && num_nearby <= 1) {
    newKeyframe = true;
  }

  // PORT ADDITION (9), off by default: with a narrow field of view, turning shows
  // space no keyframe has seen, but DLIO's rule above only adds a rotated
  // keyframe when at most one keyframe is nearby. With keyframe_by_view, a pose
  // within the distance threshold becomes a keyframe when no keyframe within
  // 1.5x that distance faces within keyframe_thresh_rot of it.
  if (params_.keyframe_by_view && std::abs(dd) <= keyframe_thresh_dist_) {
    bool seen = false;
    for (const auto& k : keyframes_) {
      if ((state_.p - k.pose.p).norm() > keyframe_thresh_dist_ * 1.5) continue;
      double ang = 2. * std::acos(std::min(1.0, static_cast<double>(std::abs(state_.q.dot(k.pose.q)))));
      if (ang * 180.0 / M_PI <= params_.keyframe_thresh_rot) {
        seen = true;
        break;
      }
    }
    newKeyframe = !seen;
  }

  if (newKeyframe) {
    addKeyframe();
  }
}

// PORT CHANGE (3): 2D convex hull (Andrew's monotone chain) of keyframe positions
// in the x-y plane, replacing pcl::ConvexHull (3D, qhull). Collinear points are
// not hull vertices.
void Lio::computeConvexHull() {
  // at least 4 keyframes for convex hull
  if (num_processed_keyframes_ < 4) {
    return;
  }

  const int n = num_processed_keyframes_;
  std::vector<Eigen::Vector2d> pts(n);
  for (int i = 0; i < n; i++) {
    pts[i] = keyframes_[i].pose.p.head<2>().cast<double>();
  }
  std::vector<int> idx(n);
  std::iota(idx.begin(), idx.end(), 0);
  std::sort(idx.begin(), idx.end(), [&](int a, int b) {
    return pts[a].x() < pts[b].x() || (pts[a].x() == pts[b].x() && pts[a].y() < pts[b].y());
  });

  std::vector<int> hull(2 * n);
  int k = 0;
  for (int i = 0; i < n; i++) {  // lower hull
    while (k >= 2 && cross2(pts[hull[k - 2]], pts[hull[k - 1]], pts[idx[i]]) <= 0) k--;
    hull[k++] = idx[i];
  }
  for (int i = n - 2, t = k + 1; i >= 0; i--) {  // upper hull
    while (k >= t && cross2(pts[hull[k - 2]], pts[hull[k - 1]], pts[idx[i]]) <= 0) k--;
    hull[k++] = idx[i];
  }
  hull.resize(std::max(k - 1, 1));

  std::sort(hull.begin(), hull.end());
  hull.erase(std::unique(hull.begin(), hull.end()), hull.end());
  keyframe_convex_ = hull;
}

// PORT CHANGE (3): 2D alpha-shape boundary replacing pcl::ConcaveHull (3D, qhull,
// alpha = keyframe distance threshold). Keyframe i is on the concave hull when, for
// some other keyframe j with |ij| <= 2 alpha, one of the two disks of radius alpha
// through i and j contains no other keyframe.
void Lio::computeConcaveHull() {
  // at least 5 keyframes for concave hull
  if (num_processed_keyframes_ < 5) {
    return;
  }

  const int n = num_processed_keyframes_;
  const double alpha = concave_alpha_;
  const double eps = 1e-9;
  std::vector<Eigen::Vector2d> pts(n);
  for (int i = 0; i < n; i++) {
    pts[i] = keyframes_[i].pose.p.head<2>().cast<double>();
  }

  keyframe_concave_.clear();
  std::vector<int> local;
  for (int i = 0; i < n; i++) {
    // Only keyframes within 2 alpha of i can share or block one of its disks.
    local.clear();
    for (int j = 0; j < n; j++) {
      if (j != i && (pts[j] - pts[i]).norm() <= 2 * alpha) local.push_back(j);
    }
    bool boundary = false;
    for (int j : local) {
      Eigen::Vector2d d = pts[j] - pts[i];
      double len = d.norm();
      if (len < eps) continue;
      double h2 = alpha * alpha - 0.25 * len * len;
      if (h2 < 0) continue;
      Eigen::Vector2d mid = 0.5 * (pts[i] + pts[j]);
      Eigen::Vector2d perp(-d.y() / len, d.x() / len);
      for (int s = -1; s <= 1 && !boundary; s += 2) {
        Eigen::Vector2d c = mid + s * std::sqrt(h2) * perp;
        bool empty = true;
        for (int m : local) {
          if (m == j) continue;
          if ((pts[m] - c).norm() < alpha - 1e-6) {
            empty = false;
            break;
          }
        }
        boundary = empty;
      }
      if (boundary) break;
    }
    if (boundary) keyframe_concave_.push_back(i);
  }
}

void Lio::pushSubmapIndices(const std::vector<float>& dists, int k, const std::vector<int>& frames) {
  // make sure dists is not empty
  if (dists.empty()) {
    return;
  }

  // maintain max heap of at most k elements
  std::priority_queue<float> pq;
  for (auto d : dists) {
    if (static_cast<int>(pq.size()) >= k && pq.top() > d) {
      pq.push(d);
      pq.pop();
    } else if (static_cast<int>(pq.size()) < k) {
      pq.push(d);
    }
  }

  // get the kth smallest element, which should be at the top of the heap
  float kth_element = pq.top();

  // get all elements smaller or equal to the kth smallest element
  for (size_t i = 0; i < dists.size(); ++i) {
    if (dists[i] <= kth_element) submap_kf_idx_curr_.push_back(frames[i]);
  }
}

void Lio::buildSubmap(const State& vehicle_state) {
  // clear vector of keyframe indices to use for submap
  submap_kf_idx_curr_.clear();

  // calculate distance between current pose and poses in keyframe set
  std::vector<float> ds;
  std::vector<int> keyframe_nn;
  for (int i = 0; i < num_processed_keyframes_; i++) {
    float d = (vehicle_state.p - keyframes_[i].pose.p).norm();
    ds.push_back(d);
    keyframe_nn.push_back(i);
  }

  // get indices for top K nearest neighbor keyframe poses
  pushSubmapIndices(ds, params_.submap_knn, keyframe_nn);

  // get convex hull indices
  computeConvexHull();

  // get distances for each keyframe on convex hull
  std::vector<float> convex_ds;
  for (const auto& c : keyframe_convex_) {
    convex_ds.push_back(ds[c]);
  }

  // get indices for top kNN for convex hull
  pushSubmapIndices(convex_ds, params_.submap_kcv, keyframe_convex_);

  // get concave hull indices
  computeConcaveHull();

  // get distances for each keyframe on concave hull
  std::vector<float> concave_ds;
  for (const auto& c : keyframe_concave_) {
    concave_ds.push_back(ds[c]);
  }

  // get indices for top kNN for concave hull
  pushSubmapIndices(concave_ds, params_.submap_kcc, keyframe_concave_);

  // sort current and previous submap kf list of indices
  std::sort(submap_kf_idx_curr_.begin(), submap_kf_idx_curr_.end());
  std::sort(submap_kf_idx_prev_.begin(), submap_kf_idx_prev_.end());

  // remove duplicate indices
  auto last = std::unique(submap_kf_idx_curr_.begin(), submap_kf_idx_curr_.end());
  submap_kf_idx_curr_.erase(last, submap_kf_idx_curr_.end());

  // check if submap has changed from previous iteration
  if (submap_kf_idx_curr_ != submap_kf_idx_prev_) {
    submap_hasChanged_ = true;

    // reinitialize submap cloud and normals
    auto submap_cloud = std::make_shared<Points>();
    auto submap_normals = std::make_shared<CovarianceList>();
    for (auto k : submap_kf_idx_curr_) {
      submap_cloud->insert(submap_cloud->end(), keyframes_[k].cloud->begin(), keyframes_[k].cloud->end());
      submap_normals->insert(submap_normals->end(), keyframes_[k].normals->begin(), keyframes_[k].normals->end());
    }
    submap_cloud_ = submap_cloud;
    submap_normals_ = submap_normals;
    submap_kdtree_ = std::make_shared<KdTree>(submap_cloud_);

    submap_kf_idx_prev_ = submap_kf_idx_curr_;
  }
}

// PORT ADDITION (10): DLIO keeps every keyframe. Past Params::max_keyframes, drop
// the keyframes farthest from the robot (the oldest first among equals). The submap
// is built from the nearest keyframes, of all of them and of the two hulls, so the
// far ones are those registration can do without. The newest keyframe always stays.
void Lio::pruneKeyframes(const State& vehicle_state) {
  const int n = static_cast<int>(keyframes_.size());
  const int cap = params_.max_keyframes;
  if (cap <= 0 || n <= cap) {
    return;
  }

  // every keyframe but the newest, with its distance from the robot; a distance
  // that is not a number (a pose that ran away) counts as farther than any other
  std::vector<std::pair<float, int>> by_dist;
  by_dist.reserve(n - 1);
  for (int i = 0; i < n - 1; i++) {
    const float d = (vehicle_state.p - keyframes_[i].pose.p).norm();
    by_dist.emplace_back(std::isfinite(d) ? d : std::numeric_limits<float>::infinity(), i);
  }
  const int drop = n - cap;  // at most n - 1, since cap is at least 1
  std::partial_sort(by_dist.begin(), by_dist.begin() + drop, by_dist.end(),
                    [](const std::pair<float, int>& a, const std::pair<float, int>& b) {
                      return a.first > b.first || (a.first == b.first && a.second < b.second);
                    });

  // where each keyframe that stays moves to
  std::vector<int> new_index(n, 0);
  for (int i = 0; i < drop; i++) {
    new_index[by_dist[i].second] = -1;
  }
  int kept = 0;
  for (int i = 0; i < n; i++) {
    if (new_index[i] < 0) continue;
    if (kept != i) keyframes_[kept] = std::move(keyframes_[i]);
    new_index[i] = kept++;
  }
  keyframes_.resize(kept);
  num_processed_keyframes_ = kept;
  status_.keyframes_dropped += drop;

  // The hulls are computed again by buildSubmap; their old indices mean nothing now.
  keyframe_convex_.clear();
  keyframe_concave_.clear();

  // The last submap's keyframes under their new indices, so an unchanged submap is
  // not built again. If one of them was dropped, no index list matches: build it.
  bool in_submap_dropped = false;
  for (auto& k : submap_kf_idx_prev_) {
    if (k < 0 || k >= n || new_index[k] < 0) {
      in_submap_dropped = true;
      break;
    }
    k = new_index[k];
  }
  if (in_submap_dropped) {
    submap_kf_idx_prev_.assign(1, -1);
  }
}

void Lio::buildKeyframesAndSubmap(const State& vehicle_state) {
  // transform the new keyframe(s) and associated covariance list(s)
  for (int i = num_processed_keyframes_; i < static_cast<int>(keyframes_.size()); i++) {
    const Eigen::Matrix4f T = keyframes_[i].T_corr;
    const Eigen::Matrix4d Td = T.cast<double>();

    auto transformed_keyframe = transformPoints(*keyframes_[i].cloud, T);

    const auto& raw_covariances = *keyframes_[i].normals;
    auto transformed_covariances = std::make_shared<CovarianceList>(raw_covariances.size());
    std::transform(raw_covariances.begin(), raw_covariances.end(), transformed_covariances->begin(),
                   [&Td](const Eigen::Matrix4d& cov) { return Eigen::Matrix4d(Td * cov * Td.transpose()); });

    ++num_processed_keyframes_;

    keyframes_[i].cloud = transformed_keyframe;
    keyframes_[i].normals = transformed_covariances;
  }

  pruneKeyframes(vehicle_state);

  buildSubmap(vehicle_state);
}

// --------------------------------------------------------------------------
// Runaway check and recovery (PORT ADDITION (13))

namespace {
// How old the checkpoint is that a pose is checked against and gone back to: long
// enough that a runaway has not reached it, short enough that the robot is still near.
constexpr double kCheckpointAge = 1.0;
// A registration can be off by a few tenths of a meter and correct itself on the next sweep.
constexpr double kRunawaySlack = 1.0;
}  // namespace

void Lio::checkpoint() {
  Checkpoint c;
  c.scan_stamp = scan_stamp_;
  c.state_stamp = first_opt_done_ ? state_stamp_ : scan_stamp_;
  c.state = state_;
  c.lidar = lidarPose_;
  c.keyframe_seq = keyframe_seq_;
  checkpoints_.push_back(c);
  // keep one checkpoint at least kCheckpointAge old, and the newer ones
  while (checkpoints_.size() >= 2 && checkpoints_[1].scan_stamp <= scan_stamp_ - kCheckpointAge) {
    checkpoints_.pop_front();
  }
}

bool Lio::runaway(double stamp) const {
  if (!state_.p.allFinite() || !state_.q.coeffs().allFinite() || !state_.v_lin_w.allFinite() ||
      !lidarPose_.p.allFinite() || !lidarPose_.q.coeffs().allFinite()) {
    return true;
  }
  if (params_.max_speed <= 0 || checkpoints_.empty()) {
    return false;
  }
  const Checkpoint& ref = checkpoints_.front();
  const double limit = params_.max_speed * std::max(0.0, stamp - ref.scan_stamp) + kRunawaySlack;
  return (state_.p - ref.state.p).norm() > limit || (lidarPose_.p - ref.lidar.p).norm() > limit;
}

// Back to the oldest checkpoint: its position and biases, at rest, turned by what the
// gyro measured since (a robot that was turning is facing elsewhere now, and the next
// registration starts from this pose). scan_time is the time the lidar pose is for.
void Lio::recover(double scan_time) {
  status_.recoveries++;

  Pose pose;  // at the newest IMU sample
  Pose at_scan;
  Eigen::Vector3f b_gyro = Eigen::Vector3f::Zero();
  Eigen::Vector3f b_accel = Eigen::Vector3f::Zero();
  long keep_seq = keyframe_seq_;

  if (!checkpoints_.empty()) {
    const Checkpoint ref = checkpoints_.front();
    pose.p = ref.state.p;
    pose.q = ref.state.q;
    at_scan = pose;
    b_gyro = ref.state.b_gyro;
    b_accel = ref.state.b_accel;
    keep_seq = ref.keyframe_seq;
    for (const auto& m : imu_buffer_) {
      if (m.stamp <= ref.state_stamp) continue;
      if (params_.imu_max_dt > 0 && m.dt > params_.imu_max_dt) continue;
      pose.q = quatStep(pose.q, m.ang_vel, m.dt);
      pose.q.normalize();
      if (m.stamp <= scan_time) {
        at_scan.q = pose.q;
      }
    }
  } else {
    // nothing to go back to: where it is if that is a place, else where it started
    const bool ok = state_.p.allFinite() && state_.q.coeffs().allFinite();
    pose.p = ok ? state_.p : Eigen::Vector3f::Zero();
    pose.q = ok ? state_.q : q_start_;
    at_scan = pose;
    if (state_.b_gyro.allFinite() && state_.b_accel.allFinite()) {
      b_gyro = state_.b_gyro;
      b_accel = state_.b_accel;
    }
  }

  state_ = State();
  state_.p = pose.p;
  state_.q = pose.q;
  state_.b_gyro = b_gyro;
  state_.b_accel = b_accel;
  if (!imu_buffer_.empty()) {
    state_stamp_ = imu_buffer_.back().stamp;
  }

  lidarPose_ = at_scan;
  T_ = Eigen::Matrix4f::Identity();
  T_.block<3, 3>(0, 0) = lidarPose_.q.toRotationMatrix();
  T_.block<3, 1>(0, 3) = lidarPose_.p;
  T_prior_ = T_;
  T_corr_ = Eigen::Matrix4f::Identity();

  geo_prev_p_ = state_.p;
  geo_prev_q_ = state_.q;
  geo_prev_vel_.setZero();
  prev_scan_stamp_ = scan_time;

  // the keyframes made since are where the runaway put them
  const size_t before = keyframes_.size();
  keyframes_.erase(std::remove_if(keyframes_.begin(), keyframes_.end(),
                                  [keep_seq](const Keyframe& k) { return k.seq > keep_seq; }),
                   keyframes_.end());
  if (keyframes_.size() != before || num_processed_keyframes_ > static_cast<int>(keyframes_.size())) {
    num_processed_keyframes_ = std::min(num_processed_keyframes_, static_cast<int>(keyframes_.size()));
    keyframe_convex_.clear();
    keyframe_concave_.clear();
    submap_kf_idx_prev_.assign(1, -1);
  }
  if (!keyframes_.empty()) {
    buildKeyframesAndSubmap(state_);
  }

  checkpoints_.clear();
  Checkpoint c;
  c.scan_stamp = scan_time;
  c.state_stamp = state_stamp_;
  c.state = state_;
  c.lidar = lidarPose_;
  c.keyframe_seq = keyframe_seq_;
  checkpoints_.push_back(c);
}

// --------------------------------------------------------------------------
// Outputs

PoseOut Lio::pose() const {
  PoseOut o;
  o.stamp = first_opt_done_ ? state_stamp_ : scan_stamp_;
  o.p = state_.p;
  o.q = state_.q;
  o.v = state_.v_lin_w;
  o.w = state_.v_ang_b;
  return o;
}

PoseOut Lio::lidar_pose() const {
  PoseOut o;
  o.stamp = scan_stamp_;
  o.p = lidarPose_.p;
  o.q = lidarPose_.q;
  o.v = geo_prev_vel_;
  o.w = state_.v_ang_b;
  return o;
}

std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> Lio::keyframe_poses() const {
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> out;
  for (const auto& k : keyframes_) out.emplace_back(k.pose.p, k.pose.q);
  return out;
}

Points Lio::last_scan_world() const {
  if (!current_scan_) return Points();
  return *transformPoints(*current_scan_, T_corr_);
}

}  // namespace lio
