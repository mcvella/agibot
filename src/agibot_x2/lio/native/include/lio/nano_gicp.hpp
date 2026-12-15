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

/***********************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2020, SMRT-AIST
 * All rights reserved.
 *
 * (Full license text in LICENSE-THIRD-PARTY.)
 *************************************************************************/

// Port of DLIO's nano_gicp (Chen, Nemiroff, Lopez, ICRA 2023,
// https://github.com/vectr-ucla/direct_lidar_inertial_odometry, commit fc8d183),
// itself derived from fast_gicp. DLIO's MIT license is in LICENSE.
//
// Changes from DLIO's nano_gicp:
//  - No PCL: the class no longer derives from pcl::Registration. Clouds are
//    std::vector<Eigen::Vector4f> (w = 1) held by shared_ptr, and the
//    LsqRegistration base (Levenberg-Marquardt / Gauss-Newton) is merged into
//    NanoGICP. The math (covariances with PLANE regularization, Mahalanobis
//    correspondences, LM step, convergence test) is unchanged.
//  - nanoflann's KdTreeFLANN<PointT> adaptor is replaced by lio::KdTree over
//    the same point vectors (same nanoflann, leaf size 25, L2 metric).
//  - Adds statistics DLIO does not expose: iterations, inlier count and a
//    PCL-style fitness (mean squared distance of inlier correspondences).
//  - OpenMP is optional (pragmas are ignored without -fopenmp).

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <vector>

#include "lio/nanoflann.hpp"

namespace lio {

using Points = std::vector<Eigen::Vector4f, Eigen::aligned_allocator<Eigen::Vector4f>>;
using PointsPtr = std::shared_ptr<Points>;
using PointsConstPtr = std::shared_ptr<const Points>;
using CovarianceList = std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

// k-d tree over a shared point vector (replaces nanoflann::KdTreeFLANN<PointT>).
class KdTree {
 public:
  explicit KdTree(PointsConstPtr cloud);
  KdTree(const KdTree&) = delete;
  KdTree& operator=(const KdTree&) = delete;

  // k nearest neighbours of q (xyz), sorted by distance. Returns the number found.
  int nearestKSearch(const float* q, int k, int* indices, float* sq_dists) const;
  const PointsConstPtr& cloud() const { return cloud_; }

 private:
  struct Adaptor {
    const Points* pts = nullptr;
    inline size_t kdtree_get_point_count() const { return pts ? pts->size() : 0; }
    inline float kdtree_get_pt(const size_t idx, const size_t dim) const { return (*pts)[idx][dim]; }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX&) const { return false; }
  };
  using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, Adaptor>, Adaptor, 3, int>;

  PointsConstPtr cloud_;
  Adaptor adaptor_;
  std::unique_ptr<Tree> tree_;
  nanoflann::SearchParams params_;
};

enum class RegularizationMethod { NONE, MIN_EIG, NORMALIZED_MIN_EIG, PLANE, FROBENIUS };
enum class LsqOptimizer { GaussNewton, LevenbergMarquardt };

class NanoGICP {
 public:
  NanoGICP();

  void setNumThreads(int n);
  void setCorrespondenceRandomness(int k) { k_correspondences_ = k; }
  void setMaxCorrespondenceDistance(double corr) { corr_dist_threshold_ = corr; }
  void setRegularizationMethod(RegularizationMethod m) { regularization_method_ = m; }
  void setRotationEpsilon(double eps) { rotation_epsilon_ = eps; }
  void setTransformationEpsilon(double eps) { transformation_epsilon_ = eps; }
  void setMaximumIterations(int iter) { max_iterations_ = iter; }
  void setInitialLambdaFactor(double f) { lm_init_lambda_factor_ = f; }

  double maxCorrespondenceDistance() const { return corr_dist_threshold_; }

  // Source: sets the cloud and builds its kd-tree (covariances are reset).
  void setInputSource(const PointsConstPtr& cloud);
  // Target: sets the cloud and builds its kd-tree (covariances are reset).
  void setInputTarget(const PointsConstPtr& cloud);
  // Target: sets only the cloud pointer (kd-tree and covariances supplied separately).
  void registerInputTarget(const PointsConstPtr& cloud) { target_ = cloud; }
  void setSourceCovariances(const std::shared_ptr<const CovarianceList>& c) { source_covs_ = c; }
  void setTargetCovariances(const std::shared_ptr<const CovarianceList>& c) { target_covs_ = c; }
  void setTargetKdTree(const std::shared_ptr<const KdTree>& t) { target_kdtree_ = t; }

  bool calculateSourceCovariances();
  bool calculateTargetCovariances();

  // Registers source to target starting from guess; result in getFinalTransformation().
  void align(const Eigen::Matrix4f& guess = Eigen::Matrix4f::Identity());

  const Eigen::Matrix4f& getFinalTransformation() const { return final_transformation_; }
  bool hasConverged() const { return converged_; }
  int iterations() const { return nr_iterations_; }
  double getFinalError() const { return final_error_; }
  const Eigen::Matrix<double, 6, 6>& getFinalHessian() const { return final_hessian_; }
  int numCorrespondences() const { return num_correspondences_; }
  // Mean squared distance of the inlier correspondences at the last linearization.
  double fitness() const { return fitness_; }

  std::shared_ptr<const CovarianceList> getSourceCovariances() const { return source_covs_; }
  std::shared_ptr<const CovarianceList> getTargetCovariances() const { return target_covs_; }
  const PointsConstPtr& source() const { return input_; }
  const PointsConstPtr& target() const { return target_; }

  std::shared_ptr<const KdTree> source_kdtree_;
  std::shared_ptr<const KdTree> target_kdtree_;
  float source_density_ = 0.f;
  float target_density_ = 0.f;

 private:
  void computeTransformation(const Eigen::Matrix4f& guess);
  bool is_converged(const Eigen::Isometry3d& delta) const;
  bool step_optimize(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta);
  bool step_gn(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta);
  bool step_lm(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta);
  void update_correspondences(const Eigen::Isometry3d& trans);
  double linearize(const Eigen::Isometry3d& trans, Eigen::Matrix<double, 6, 6>* H, Eigen::Matrix<double, 6, 1>* b);
  double compute_error(const Eigen::Isometry3d& trans);
  bool calculate_covariances(const Points& cloud, const KdTree& kdtree, CovarianceList& covariances, float& density);

  PointsConstPtr input_;
  PointsConstPtr target_;
  std::shared_ptr<const CovarianceList> source_covs_;
  std::shared_ptr<const CovarianceList> target_covs_;

  int num_threads_ = 1;
  int k_correspondences_ = 20;
  double corr_dist_threshold_;
  RegularizationMethod regularization_method_ = RegularizationMethod::PLANE;

  // LsqRegistration state (defaults as in DLIO's LsqRegistration constructor).
  double rotation_epsilon_ = 2e-3;
  double transformation_epsilon_ = 5e-4;
  int max_iterations_ = 64;
  LsqOptimizer lsq_optimizer_type_ = LsqOptimizer::LevenbergMarquardt;
  int lm_max_iterations_ = 10;
  double lm_init_lambda_factor_ = 1e-9;
  double lm_lambda_ = -1.0;
  Eigen::Matrix<double, 6, 6> final_hessian_ = Eigen::Matrix<double, 6, 6>::Identity();
  double final_error_ = 0.0;
  Eigen::Matrix4f final_transformation_ = Eigen::Matrix4f::Identity();
  bool converged_ = false;
  int nr_iterations_ = 0;

  CovarianceList mahalanobis_;
  std::vector<int> correspondences_;
  std::vector<float> sq_distances_;
  int num_correspondences_ = 0;
  double fitness_ = 0.0;
};

}  // namespace lio
