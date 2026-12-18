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

// lio: a standalone port of the core of DLIO, Direct LiDAR-Inertial Odometry
// (Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez, ICRA 2023,
// https://github.com/vectr-ucla/direct_lidar_inertial_odometry, commit fc8d183).
// DLIO is MIT licensed; its LICENSE is kept next to this code (lio/LICENSE).
// No ROS, no PCL: Eigen only, OpenMP optional.
//
// What is kept from DLIO (src/dlio/odom.cc): IMU calibration and gravity
// alignment, IMU-to-base transform with lever arm, continuous-time IMU
// integration (constant jerk / angular acceleration) for the scan prior and
// per-point deskew, crop box + voxel filter, scan-to-submap GICP (nano_gicp),
// the geometric observer (propagateState / updateState), keyframes, submap from
// kNN + convex + concave hull keyframes, and the adaptive parameters.
//
// What changed (each is also commented where it happens in src/lio.cpp):
//  1. No ROS: callbacks became add_imu() / add_cloud(); no publishing, no CPU or
//     RAM metrics, no debug printing, no map node.
//  2. No PCL: clouds are std::vector<Eigen::Vector4f>; voxel grid (centroid per
//     leaf, as pcl::VoxelGrid), crop box (negative, as pcl::CropBox) and
//     transforms are reimplemented.
//  3. Keyframe hulls: PCL's 3D ConvexHull / ConcaveHull (qhull) are replaced by
//     a 2D convex hull of the keyframe positions (Andrew's monotone chain) and a
//     2D alpha-shape boundary (a keyframe is on the concave hull when an empty
//     disk of radius alpha touches it and another keyframe). Hulls are computed
//     in the gravity-aligned x-y plane; alpha = keyframe distance threshold, as
//     in DLIO.
//  4. Single-threaded and deterministic: the submap is built synchronously at the
//     end of each add_cloud() instead of in a std::async task, so the next scan
//     always uses the newest submap (DLIO uses it when the task has finished).
//     Metrics are computed in-line instead of in a detached thread.
//  5. IMU data cannot be waited for: if the newest IMU sample is older than the
//     sweep's last point, the newest sample is held constant to the sweep end
//     (DLIO blocks the lidar callback until IMU data arrives). Out-of-order or
//     duplicate IMU samples are dropped, and so are sweeps that start before the
//     previous sweep's median time (repeated deliveries; DLIO reports a bad
//     time sync for those and registers them again without deskew).
//  6. integrateImuInternal: DLIO interpolates a point's orientation starting
//     from the orientation already advanced to the *next* IMU sample, which
//     over-rotates by up to one IMU period (small at 200 Hz, ~10 deg at 18 Hz and
//     180 deg/s). By default we start from the previous sample's orientation;
//     Params::dlio_exact_interp = true restores DLIO's behavior.
//  7. Scan stamp: always the median unique point time (DLIO uses the header
//     stamp when deskew is off). Point times are relative to t_first_point and
//     are shifted so the first point is at t_first_point (DLIO's
//     computeTimeOffset = true).
//  8. Spaciousness (adaptive keyframe distance) is the median horizontal range
//     of the cropped scan with the lidar's points rotated into base_link axes
//     (DLIO uses the lidar frame's x-y, which is wrong for a tilted or sideways
//     lidar).
//  9. Optional, off by default (Params::keyframe_by_view): for narrow
//     field-of-view lidars, also add a keyframe when no nearby keyframe faces the
//     same way. DLIO assumes a 360 deg lidar, where turning in place reveals
//     nothing new; with a ~100 deg view the scan-to-submap overlap collapses
//     after a turn (seen in tests/test_synthetic.py).
// 10. A cap on the keyframes kept (Params::max_keyframes, default 500; 0 keeps
//     them all, as DLIO does). DLIO holds every keyframe's cloud and covariances
//     for the whole run. Walking, that stays small: 20 keyframes after 46 m on
//     an X2. An estimate that runs away makes a keyframe of every sweep and a
//     submap of all of them: one X2 held 9,000 keyframes and 8 GB. Past the cap
//     the keyframes farthest from the robot are dropped; the submap is built
//     from the nearest ones, so those stay.
// 11. The observer's corrections are bounded (Params::geo_bounded, on by
//     default). DLIO applies gain * dt * error with dt the time since the last
//     registered sweep, which is sound for sweeps 0.1 s apart. For a sweep that
//     comes late, Kp * dt passes 1 at 0.22 s and 2 at 0.44 s: the position
//     overshoots the registration, further with every late sweep, and the
//     estimate runs away. A busy robot delivers sweeps 0.5 s apart, a gap makes
//     it seconds. Bounded, position and orientation move at most onto the
//     registration, velocity by at most half the error over the time it built
//     up in, and the biases as for a sweep geo_bias_max_dt late: the error then
//     shrinks every sweep however late it is. Sweeps up to 0.2 s apart are
//     corrected exactly as in DLIO.
// 12. IMU samples are not integrated across a gap (Params::imu_max_dt, 0.5 s;
//     0 integrates everything, as DLIO does). One sample after a gap would be
//     applied over the whole gap: 5 s of one noisy acceleration is meters. The
//     state holds over the gap instead, and a sweep whose time range contains
//     one is registered from the last pose without deskew.
// 13. A runaway is caught and undone (Params::max_speed, 3 m/s; 0 turns the
//     check off). DLIO has no check on its own estimate: once a registration or
//     the observer goes wrong, the error feeds the next prior and the pose
//     leaves at any speed. After every registration, and every IMU step, the
//     pose is compared with a checkpoint about a second old: farther from it
//     than max_speed allows (plus 1 m for a bad registration that corrects
//     itself), or not a number, is a runaway. The estimator then goes back to
//     that checkpoint's position and biases, turned by what the gyro measured
//     since, at rest; drops the keyframes made after it; and carries on in the
//     same frame. Non-finite IMU samples are ignored.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <deque>
#include <memory>
#include <vector>

#include "lio/nano_gicp.hpp"

namespace lio {

// Parameters with DLIO's defaults from cfg/dlio.yaml and cfg/params.yaml.
struct Params {
  // Extrinsics (cfg/dlio.yaml: extrinsics). Map points from the sensor frame to
  // base_link: p_base = T * p_sensor. Rotation of baselink2imu turns IMU axes into
  // base_link axes; its translation is the lever arm for the accelerometer.
  Eigen::Matrix4f baselink2imu = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f baselink2lidar = Eigen::Matrix4f::Identity();

  bool deskew = true;           // pointcloud/deskew
  bool voxelize = true;         // pointcloud/voxelize
  bool adaptive = true;         // adaptive
  double gravity = 9.80665;     // odom/gravity

  double keyframe_thresh_dist = 1.0;  // odom/keyframe/threshD (overridden when adaptive)
  double keyframe_thresh_rot = 45.0;  // odom/keyframe/threshR [deg]
  int submap_knn = 10;                // odom/submap/keyframe/knn
  int submap_kcv = 10;                // odom/submap/keyframe/kcv
  int submap_kcc = 10;                // odom/submap/keyframe/kcc

  double crop_size = 1.0;   // odom/preprocessing/cropBoxFilter/size (lidar frame, removed inside)
  double voxel_res = 0.25;  // odom/preprocessing/voxelFilter/res

  // IMU (cfg/dlio.yaml imu/*, cfg/params.yaml odom/imu/*)
  bool imu_calibration = true;   // imu/calibration: estimate biases + gravity at start
  bool calibrate_gyro = true;    // odom/imu/calibration/gyro
  bool calibrate_accel = true;   // odom/imu/calibration/accel
  bool gravity_align = true;     // odom/imu/approximateGravity
  double imu_calib_time = 3.0;   // odom/imu/calibration/time [s]
  int imu_buffer_size = 5000;    // odom/imu/bufferSize
  // Used only when imu_calibration is false (imu/intrinsics).
  Eigen::Vector3f prior_accel_bias = Eigen::Vector3f::Zero();
  Eigen::Vector3f prior_gyro_bias = Eigen::Vector3f::Zero();
  Eigen::Matrix3f accel_sm = Eigen::Matrix3f::Identity();

  // GICP (odom/gicp/*)
  int gicp_min_num_points = 64;
  int gicp_k_correspondences = 16;
  double gicp_max_corr_dist = 0.5;
  int gicp_max_iter = 32;
  double gicp_transformation_ep = 0.01;
  double gicp_rotation_ep = 0.01;
  double gicp_init_lambda_factor = 1e-9;

  // Geometric observer (odom/geo/*)
  double geo_Kp = 4.5;
  double geo_Kv = 11.25;
  double geo_Kq = 4.0;
  double geo_Kab = 2.25;
  double geo_Kgb = 1.0;
  double geo_abias_max = 5.0;
  double geo_gbias_max = 0.5;

  int num_threads = 0;  // 0 = OpenMP max (1 without OpenMP)

  // Port-specific (see header comment, items 5, 6 and 9 to 13).
  bool imu_extrapolate = true;
  bool dlio_exact_interp = false;
  bool keyframe_by_view = false;
  int max_keyframes = 500;  // 0: no cap
  bool geo_bounded = true;
  double geo_bias_max_dt = 0.2;
  double imu_max_dt = 0.5;  // 0: no limit
  double max_speed = 3.0;   // m/s; 0: no runaway check
};

struct PoseOut {
  double stamp = 0.0;
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
  Eigen::Vector3f v = Eigen::Vector3f::Zero();  // world-frame linear velocity
  Eigen::Vector3f w = Eigen::Vector3f::Zero();  // body angular velocity
};

struct Status {
  long frames = 0;              // clouds passed to add_cloud
  long registered = 0;          // clouds registered by GICP
  long skipped_no_imu = 0;      // before IMU calibration / first IMU sample
  long skipped_few_points = 0;  // <= gicp_min_num_points after filtering
  long skipped_stale = 0;       // sweep not newer than the previous one (repeat delivery)
  long bad_time_sync = 0;       // IMU integration failed: deskew/prior fell back to last pose
  long imu_extrapolated = 0;    // sweeps whose end was past the newest IMU sample
  long imu_samples = 0;
  long imu_gaps = 0;            // samples more than imu_max_dt after the one before
  long imu_bad = 0;             // samples with a value that is not a number
  long recoveries = 0;          // runaways undone (max_speed)
  bool imu_calibrated = false;
  bool initialized = false;     // first keyframe set
  int keyframes = 0;
  long keyframes_dropped = 0;   // removed by the cap (max_keyframes)
  int submap_keyframes = 0;
  int submap_points = 0;
  int source_points = 0;        // last scan after voxel filter
  int raw_points = 0;           // last scan after NaN removal and crop box
  double last_fitness = 0.0;    // mean squared NN distance of inliers [m^2]
  int last_iterations = 0;
  int last_correspondences = 0;
  bool last_converged = false;
  double last_ms = 0.0;
  double total_ms = 0.0;        // summed over registered frames
  double keyframe_thresh_dist = 0.0;
  double max_corr_dist = 0.0;
  Eigen::Vector3f gyro_bias = Eigen::Vector3f::Zero();
  Eigen::Vector3f accel_bias = Eigen::Vector3f::Zero();
};

class Lio {
 public:
  explicit Lio(const Params& params = Params());

  // One IMU sample in the IMU's own axes: angular velocity [rad/s], specific force [m/s^2].
  void add_imu(double stamp, const Eigen::Vector3f& gyro, const Eigen::Vector3f& accel);

  // One lidar sweep in the lidar frame. xyz is n x 3 row-major; rel_times (may be
  // null) are seconds from t_first_point. Returns true if GICP registered it.
  bool add_cloud(double t_first_point, const float* xyz, const float* rel_times, size_t n);

  PoseOut pose() const;        // observer state (DLIO's published odometry)
  PoseOut lidar_pose() const;  // last GICP result, at the scan stamp
  const Status& status() const { return status_; }
  const Params& params() const { return params_; }

  // Keyframe poses (position + quaternion), for inspection.
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> keyframe_poses() const;
  // The current submap (world frame, n x 4 with w = 1).
  PointsConstPtr submap() const { return submap_cloud_; }
  // The last voxelized, deskewed scan in the world frame after GICP correction.
  Points last_scan_world() const;

 private:
  struct ImuMeas {
    double stamp;
    double dt;  // difference between this and the previous measurement
    Eigen::Vector3f ang_vel;
    Eigen::Vector3f lin_accel;
  };
  struct Pose {
    Eigen::Vector3f p = Eigen::Vector3f::Zero();
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
  };
  struct State {
    Eigen::Vector3f p = Eigen::Vector3f::Zero();
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
    Eigen::Vector3f v_lin_w = Eigen::Vector3f::Zero();
    Eigen::Vector3f v_lin_b = Eigen::Vector3f::Zero();
    Eigen::Vector3f v_ang_b = Eigen::Vector3f::Zero();
    Eigen::Vector3f v_ang_w = Eigen::Vector3f::Zero();
    Eigen::Vector3f b_gyro = Eigen::Vector3f::Zero();
    Eigen::Vector3f b_accel = Eigen::Vector3f::Zero();
  };
  struct Keyframe {
    Pose pose;
    PointsConstPtr cloud;
    std::shared_ptr<const CovarianceList> normals;
    Eigen::Matrix4f T_corr;
    long seq = 0;  // order of creation, from 1
  };
  // The estimate after a registered sweep, to go back to (header comment, item 13).
  struct Checkpoint {
    double scan_stamp = 0.0;   // the sweep's time: lidar is the pose then
    double state_stamp = 0.0;  // the newest IMU sample's time: state is the pose then
    State state;
    Pose lidar;
    long keyframe_seq = 0;     // the newest keyframe then
  };
  using Frames = std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>;

  void transformImu(double stamp, Eigen::Vector3f& ang_vel, Eigen::Vector3f& lin_accel);
  void preprocessPoints();
  void deskewPointcloud();
  void initializeInputTarget();
  void setInputSource();
  void getNextPose();
  bool imuMeasFromTimeRange(double start_time, double end_time, std::vector<ImuMeas>& out);
  Frames integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init,
                      Eigen::Vector3f v_init, const std::vector<double>& sorted_timestamps);
  Frames integrateImuInternal(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                              const std::vector<double>& sorted_timestamps, const std::vector<ImuMeas>& meas);
  void propagateGICP();
  void propagateState(const ImuMeas& m);
  void updateState();
  void setAdaptiveParams();
  void computeMetrics();
  void updateKeyframes();
  void computeConvexHull();
  void computeConcaveHull();
  void pushSubmapIndices(const std::vector<float>& dists, int k, const std::vector<int>& frames);
  void pruneKeyframes(const State& vehicle_state);
  void addKeyframe();
  void checkpoint();
  bool runaway(double stamp) const;
  void recover(double scan_time);
  void buildSubmap(const State& vehicle_state);
  void buildKeyframesAndSubmap(const State& vehicle_state);

  Params params_;
  Status status_;
  int num_threads_ = 1;

  // Flags
  bool first_valid_scan_ = false;
  bool first_imu_received_ = false;
  bool imu_calibrated_ = false;
  bool submap_hasChanged_ = true;
  bool deskew_status_ = false;
  bool first_opt_done_ = false;
  bool stale_ = false;

  // Keyframes
  std::vector<Keyframe> keyframes_;
  long keyframe_seq_ = 0;
  std::deque<Checkpoint> checkpoints_;  // oldest first; the front is about a second old
  Eigen::Quaternionf q_start_ = Eigen::Quaternionf::Identity();  // gravity-aligned start
  int num_processed_keyframes_ = 0;
  std::vector<int> keyframe_convex_;
  std::vector<int> keyframe_concave_;
  double keyframe_thresh_dist_;
  double concave_alpha_;

  // Point clouds
  Points original_scan_;               // lidar frame, after NaN removal + crop box
  std::vector<float> original_times_;  // relative point times of original_scan_
  double scan_header_stamp_ = 0.0;
  PointsPtr deskewed_scan_;            // world frame (prior)
  PointsConstPtr current_scan_;        // world frame (prior), voxelized

  // Submap
  PointsConstPtr submap_cloud_;
  std::shared_ptr<const CovarianceList> submap_normals_;
  std::shared_ptr<const KdTree> submap_kdtree_;
  std::vector<int> submap_kf_idx_curr_;
  std::vector<int> submap_kf_idx_prev_;

  // Timestamps
  double scan_stamp_ = 0.0;
  double prev_scan_stamp_ = 0.0;

  // GICP
  NanoGICP gicp_;

  // Transformations
  Eigen::Matrix4f T_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f T_prior_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f T_corr_ = Eigen::Matrix4f::Identity();

  // Extrinsics
  Eigen::Matrix3f imu_R_;
  Eigen::Vector3f imu_t_;
  Eigen::Matrix4f baselink2lidar_T_;

  // IMU
  bool have_first_imu_stamp_ = false;
  double first_imu_stamp_ = 0.0;
  bool have_prev_imu_stamp_ = false;
  double prev_imu_stamp_ = 0.0;
  ImuMeas imu_meas_{};
  std::deque<ImuMeas> imu_buffer_;  // oldest first (DLIO: newest first)
  double last_imu_stamp_seen_ = -1e300;
  // transformImu's function-static state in DLIO
  bool tf_have_prev_ = false;
  double tf_prev_stamp_ = 0.0;
  Eigen::Vector3f tf_ang_vel_cg_prev_ = Eigen::Vector3f::Zero();
  // calibration accumulators (function statics in DLIO)
  int calib_num_samples_ = 0;
  Eigen::Vector3f calib_gyro_avg_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f calib_accel_avg_ = Eigen::Vector3f::Zero();

  // Geometric observer
  Eigen::Vector3f geo_prev_p_ = Eigen::Vector3f::Zero();
  Eigen::Quaternionf geo_prev_q_ = Eigen::Quaternionf::Identity();
  Eigen::Vector3f geo_prev_vel_ = Eigen::Vector3f::Zero();

  State state_;
  Pose lidarPose_;
  double state_stamp_ = 0.0;

  // Metrics (low-pass filtered; function statics in DLIO)
  bool have_spaciousness_ = false;
  float spaciousness_prev_ = 0.f;
  float spaciousness_ = 0.f;
  bool have_density_ = false;
  float density_prev_ = 0.f;
  float density_ = 0.f;
};

}  // namespace lio
