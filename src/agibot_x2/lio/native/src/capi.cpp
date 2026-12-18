// A C interface to lio::Lio, for Python's ctypes: no Python headers, so one library
// serves every Python version on a platform.
//
//   void* lio_new();                          parameters at their defaults
//   int   lio_set(h, name, value);            a numeric or boolean parameter by name; 0 if unknown
//   void  lio_set_mount(h, which, T[16]);     "lidar" or "imu": 4x4 row-major base_link <- sensor
//   int   lio_start(h);                       build the estimator from the parameters; 0 on error
//   void  lio_add_imu(h, t, gyro[3], accel[3])
//   int   lio_add_cloud(h, t_first, xyz, rel_times, n)   1 if registered
//   void  lio_pose(h, out[17])               observer state (see POSE_FIELDS in lio/__init__.py)
//   void  lio_lidar_pose(h, out[17])         last scan registration
//   void  lio_status(h, out[32])             see STATUS_FIELDS in lio/__init__.py
//   void  lio_free(h)
//
// Calls on one handle must not overlap; the Python side holds a lock.

#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "lio/lio.hpp"

namespace {

struct Handle {
  lio::Params params;
  std::unique_ptr<lio::Lio> lio;
};

template <typename T>
void put(std::map<std::string, std::function<void(lio::Params&, double)>>& m, const char* name,
         T lio::Params::*field) {
  m[name] = [field](lio::Params& p, double v) { p.*field = static_cast<T>(v); };
}

const std::map<std::string, std::function<void(lio::Params&, double)>>& setters() {
  static const auto table = [] {
    std::map<std::string, std::function<void(lio::Params&, double)>> m;
    put(m, "deskew", &lio::Params::deskew);
    put(m, "voxelize", &lio::Params::voxelize);
    put(m, "adaptive", &lio::Params::adaptive);
    put(m, "gravity", &lio::Params::gravity);
    put(m, "keyframe_thresh_dist", &lio::Params::keyframe_thresh_dist);
    put(m, "keyframe_thresh_rot", &lio::Params::keyframe_thresh_rot);
    put(m, "submap_knn", &lio::Params::submap_knn);
    put(m, "submap_kcv", &lio::Params::submap_kcv);
    put(m, "submap_kcc", &lio::Params::submap_kcc);
    put(m, "crop_size", &lio::Params::crop_size);
    put(m, "voxel_res", &lio::Params::voxel_res);
    put(m, "imu_calibration", &lio::Params::imu_calibration);
    put(m, "calibrate_gyro", &lio::Params::calibrate_gyro);
    put(m, "calibrate_accel", &lio::Params::calibrate_accel);
    put(m, "gravity_align", &lio::Params::gravity_align);
    put(m, "imu_calib_time", &lio::Params::imu_calib_time);
    put(m, "imu_buffer_size", &lio::Params::imu_buffer_size);
    put(m, "gicp_min_num_points", &lio::Params::gicp_min_num_points);
    put(m, "gicp_k_correspondences", &lio::Params::gicp_k_correspondences);
    put(m, "gicp_max_corr_dist", &lio::Params::gicp_max_corr_dist);
    put(m, "gicp_max_iter", &lio::Params::gicp_max_iter);
    put(m, "gicp_transformation_ep", &lio::Params::gicp_transformation_ep);
    put(m, "gicp_rotation_ep", &lio::Params::gicp_rotation_ep);
    put(m, "gicp_init_lambda_factor", &lio::Params::gicp_init_lambda_factor);
    put(m, "geo_Kp", &lio::Params::geo_Kp);
    put(m, "geo_Kv", &lio::Params::geo_Kv);
    put(m, "geo_Kq", &lio::Params::geo_Kq);
    put(m, "geo_Kab", &lio::Params::geo_Kab);
    put(m, "geo_Kgb", &lio::Params::geo_Kgb);
    put(m, "geo_abias_max", &lio::Params::geo_abias_max);
    put(m, "geo_gbias_max", &lio::Params::geo_gbias_max);
    put(m, "num_threads", &lio::Params::num_threads);
    put(m, "imu_extrapolate", &lio::Params::imu_extrapolate);
    put(m, "dlio_exact_interp", &lio::Params::dlio_exact_interp);
    put(m, "keyframe_by_view", &lio::Params::keyframe_by_view);
    put(m, "max_keyframes", &lio::Params::max_keyframes);
    put(m, "geo_bounded", &lio::Params::geo_bounded);
    put(m, "geo_bias_max_dt", &lio::Params::geo_bias_max_dt);
    put(m, "imu_max_dt", &lio::Params::imu_max_dt);
    put(m, "max_speed", &lio::Params::max_speed);
    return m;
  }();
  return table;
}

void pose_out(const lio::PoseOut& p, double* out) {
  out[0] = p.stamp;
  for (int i = 0; i < 3; ++i) out[1 + i] = p.p[i];
  out[4] = p.q.w();
  out[5] = p.q.x();
  out[6] = p.q.y();
  out[7] = p.q.z();
  for (int i = 0; i < 3; ++i) out[8 + i] = p.v[i];
  for (int i = 0; i < 3; ++i) out[11 + i] = p.w[i];
  out[14] = out[15] = out[16] = 0.0;
}

}  // namespace

extern "C" {

void* lio_new() { return new Handle(); }

void lio_free(void* h) { delete static_cast<Handle*>(h); }

int lio_set(void* h, const char* name, double value) {
  auto* hd = static_cast<Handle*>(h);
  const auto& table = setters();
  auto it = table.find(name);
  if (it == table.end()) return 0;
  it->second(hd->params, value);
  return 1;
}

int lio_set_mount(void* h, const char* which, const double* T) {
  auto* hd = static_cast<Handle*>(h);
  Eigen::Matrix4f M;
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c) M(r, c) = static_cast<float>(T[r * 4 + c]);
  if (std::strcmp(which, "lidar") == 0) {
    hd->params.baselink2lidar = M;
  } else if (std::strcmp(which, "imu") == 0) {
    hd->params.baselink2imu = M;
  } else {
    return 0;
  }
  return 1;
}

int lio_start(void* h) {
  auto* hd = static_cast<Handle*>(h);
  try {
    hd->lio = std::make_unique<lio::Lio>(hd->params);
  } catch (...) {
    return 0;
  }
  return 1;
}

void lio_add_imu(void* h, double t, const double* gyro, const double* accel) {
  auto* hd = static_cast<Handle*>(h);
  if (!hd->lio) return;
  hd->lio->add_imu(t, Eigen::Vector3f(gyro[0], gyro[1], gyro[2]),
                   Eigen::Vector3f(accel[0], accel[1], accel[2]));
}

int lio_add_cloud(void* h, double t_first, const float* xyz, const float* rel_times, size_t n) {
  auto* hd = static_cast<Handle*>(h);
  if (!hd->lio) return 0;
  return hd->lio->add_cloud(t_first, xyz, rel_times, n) ? 1 : 0;
}

void lio_pose(void* h, double* out) {
  auto* hd = static_cast<Handle*>(h);
  pose_out(hd->lio ? hd->lio->pose() : lio::PoseOut(), out);
}

void lio_lidar_pose(void* h, double* out) {
  auto* hd = static_cast<Handle*>(h);
  pose_out(hd->lio ? hd->lio->lidar_pose() : lio::PoseOut(), out);
}

void lio_status(void* h, double* out) {
  auto* hd = static_cast<Handle*>(h);
  if (!hd->lio) {
    std::memset(out, 0, sizeof(double) * 32);
    return;
  }
  const lio::Status& s = hd->lio->status();
  const double vals[32] = {
      double(s.frames), double(s.registered), double(s.skipped_no_imu), double(s.skipped_few_points),
      double(s.skipped_stale), double(s.bad_time_sync), double(s.imu_extrapolated), double(s.imu_samples),
      s.imu_calibrated ? 1.0 : 0.0, s.initialized ? 1.0 : 0.0, double(s.keyframes), double(s.submap_keyframes),
      double(s.submap_points), double(s.source_points), double(s.raw_points), s.last_fitness,
      double(s.last_iterations), double(s.last_correspondences), s.last_converged ? 1.0 : 0.0, s.last_ms,
      s.total_ms, s.keyframe_thresh_dist, s.max_corr_dist, double(s.keyframes_dropped),
      double(s.imu_gaps), double(s.imu_bad), double(s.recoveries), 0.0, 0.0, 0.0, 0.0, 0.0};
  std::memcpy(out, vals, sizeof(vals));
}

}  // extern "C"
