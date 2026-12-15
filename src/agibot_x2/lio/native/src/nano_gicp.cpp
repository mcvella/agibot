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

// Port of DLIO's nano_gicp (src/nano_gicp/nano_gicp.cc and lsq_registration.cc,
// commit fc8d183) without PCL. See include/lio/nano_gicp.hpp for the changes.

#include "lio/nano_gicp.hpp"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lio {

namespace {

inline int thread_id() {
#ifdef _OPENMP
  return omp_get_thread_num();
#else
  return 0;
#endif
}

inline Eigen::Matrix3d skewd(const Eigen::Vector3d& x) {
  Eigen::Matrix3d skew = Eigen::Matrix3d::Zero();
  skew(0, 1) = -x[2];
  skew(0, 2) = x[1];
  skew(1, 0) = x[2];
  skew(1, 2) = -x[0];
  skew(2, 0) = -x[1];
  skew(2, 1) = x[0];
  return skew;
}

inline Eigen::Quaterniond so3_exp(const Eigen::Vector3d& omega) {
  double theta_sq = omega.dot(omega);
  double imag_factor;
  double real_factor;
  if (theta_sq < 1e-10) {
    double theta_quad = theta_sq * theta_sq;
    imag_factor = 0.5 - 1.0 / 48.0 * theta_sq + 1.0 / 3840.0 * theta_quad;
    real_factor = 1.0 - 1.0 / 8.0 * theta_sq + 1.0 / 384.0 * theta_quad;
  } else {
    double theta = std::sqrt(theta_sq);
    double half_theta = 0.5 * theta;
    imag_factor = std::sin(half_theta) / theta;
    real_factor = std::cos(half_theta);
  }
  return Eigen::Quaterniond(real_factor, imag_factor * omega.x(), imag_factor * omega.y(), imag_factor * omega.z());
}

}  // namespace

// ---------------------------------------------------------------- KdTree

KdTree::KdTree(PointsConstPtr cloud) : cloud_(std::move(cloud)) {
  adaptor_.pts = cloud_.get();
  // Leaf size 25 as in DLIO's nanoflann_adaptor.h; the index is built here.
  tree_ = std::make_unique<Tree>(3, adaptor_, nanoflann::KDTreeSingleIndexAdaptorParams(25));
  params_.sorted = false;  // DLIO default; KNN results are sorted by the result set anyway
}

int KdTree::nearestKSearch(const float* q, int k, int* indices, float* sq_dists) const {
  nanoflann::KNNResultSet<float, int> result(k);
  result.init(indices, sq_dists);
  tree_->findNeighbors(result, q, params_);
  return static_cast<int>(result.size());
}

// ---------------------------------------------------------------- NanoGICP

NanoGICP::NanoGICP() {
#ifdef _OPENMP
  num_threads_ = omp_get_max_threads();
#else
  num_threads_ = 1;
#endif
  corr_dist_threshold_ = std::numeric_limits<float>::max();
}

void NanoGICP::setNumThreads(int n) {
#ifdef _OPENMP
  num_threads_ = n > 0 ? n : omp_get_max_threads();
#else
  (void)n;
  num_threads_ = 1;
#endif
}

void NanoGICP::setInputSource(const PointsConstPtr& cloud) {
  if (input_ == cloud) {
    return;
  }
  input_ = cloud;
  source_kdtree_ = std::make_shared<KdTree>(cloud);
  source_covs_.reset();
}

void NanoGICP::setInputTarget(const PointsConstPtr& cloud) {
  if (target_ == cloud) {
    return;
  }
  target_ = cloud;
  target_kdtree_ = std::make_shared<KdTree>(cloud);
  target_covs_.reset();
}

bool NanoGICP::calculateSourceCovariances() {
  auto covs = std::make_shared<CovarianceList>();
  float density = 0.f;
  bool ret = calculate_covariances(*input_, *source_kdtree_, *covs, density);
  source_covs_ = covs;
  source_density_ = density;
  return ret;
}

bool NanoGICP::calculateTargetCovariances() {
  auto covs = std::make_shared<CovarianceList>();
  float density = 0.f;
  bool ret = calculate_covariances(*target_, *target_kdtree_, *covs, density);
  target_covs_ = covs;
  target_density_ = density;
  return ret;
}

void NanoGICP::align(const Eigen::Matrix4f& guess) {
  final_transformation_ = Eigen::Matrix4f::Identity();
  converged_ = false;
  nr_iterations_ = 0;
  if (!input_ || !target_ || input_->empty() || target_->empty()) {
    return;
  }
  computeTransformation(guess);
}

void NanoGICP::computeTransformation(const Eigen::Matrix4f& guess) {
  if (source_covs_ == nullptr || source_covs_->size() != input_->size()) {
    calculateSourceCovariances();
  }
  if (target_covs_ == nullptr || target_covs_->size() != target_->size()) {
    calculateTargetCovariances();
  }

  // LsqRegistration::computeTransformation
  Eigen::Isometry3d x0 = Eigen::Isometry3d(guess.cast<double>());
  lm_lambda_ = -1.0;
  converged_ = false;
  for (int i = 0; i < max_iterations_ && !converged_; i++) {
    nr_iterations_ = i + 1;  // DLIO/PCL store i; we report iterations performed
    Eigen::Isometry3d delta;
    if (!step_optimize(x0, delta)) {
      break;  // "lm not converged!!" in DLIO
    }
    converged_ = is_converged(delta);
  }
  final_transformation_ = x0.cast<float>().matrix();
}

bool NanoGICP::is_converged(const Eigen::Isometry3d& delta) const {
  Eigen::Matrix3d R = delta.linear() - Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = delta.translation();
  Eigen::Matrix3d r_delta = 1.0 / rotation_epsilon_ * R.array().abs();
  Eigen::Vector3d t_delta = 1.0 / transformation_epsilon_ * t.array().abs();
  return std::max(r_delta.maxCoeff(), t_delta.maxCoeff()) < 1;
}

bool NanoGICP::step_optimize(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta) {
  switch (lsq_optimizer_type_) {
    case LsqOptimizer::LevenbergMarquardt:
      return step_lm(x0, delta);
    case LsqOptimizer::GaussNewton:
      return step_gn(x0, delta);
  }
  return step_lm(x0, delta);
}

bool NanoGICP::step_gn(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta) {
  Eigen::Matrix<double, 6, 6> H;
  Eigen::Matrix<double, 6, 1> b;
  double y0 = linearize(x0, &H, &b);
  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(H);
  Eigen::Matrix<double, 6, 1> d = solver.solve(-b);
  delta.setIdentity();
  delta.linear() = so3_exp(d.head<3>()).toRotationMatrix();
  delta.translation() = d.tail<3>();
  x0 = delta * x0;
  final_hessian_ = H;
  final_error_ = y0;
  return true;
}

bool NanoGICP::step_lm(Eigen::Isometry3d& x0, Eigen::Isometry3d& delta) {
  Eigen::Matrix<double, 6, 6> H;
  Eigen::Matrix<double, 6, 1> b;
  double y0 = linearize(x0, &H, &b);
  if (lm_lambda_ < 0.0) {
    lm_lambda_ = lm_init_lambda_factor_ * H.diagonal().array().abs().maxCoeff();
  }
  double nu = 2.0;
  for (int i = 0; i < lm_max_iterations_; i++) {
    Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(H + lm_lambda_ * Eigen::Matrix<double, 6, 6>::Identity());
    Eigen::Matrix<double, 6, 1> d = solver.solve(-b);
    delta.setIdentity();
    delta.linear() = so3_exp(d.head<3>()).toRotationMatrix();
    delta.translation() = d.tail<3>();
    Eigen::Isometry3d xi = delta * x0;
    double yi = compute_error(xi);
    double rho = (y0 - yi) / (d.dot(lm_lambda_ * d - b));
    if (rho < 0) {
      if (is_converged(delta)) {
        return true;
      }
      lm_lambda_ = nu * lm_lambda_;
      nu = 2 * nu;
      continue;
    }
    x0 = xi;
    lm_lambda_ = lm_lambda_ * std::max(1.0 / 3.0, 1 - std::pow(2 * rho - 1, 3));
    final_hessian_ = H;
    final_error_ = yi;
    return true;
  }
  return false;
}

void NanoGICP::update_correspondences(const Eigen::Isometry3d& trans) {
  const Points& src = *input_;
  const Points& tgt = *target_;
  const CovarianceList& covs_A = *source_covs_;
  const CovarianceList& covs_B = *target_covs_;
  const int n = static_cast<int>(src.size());
  Eigen::Isometry3f trans_f = trans.cast<float>();
  correspondences_.resize(n);
  sq_distances_.resize(n);
  mahalanobis_.resize(n);
  const double max_sq = corr_dist_threshold_ * corr_dist_threshold_;

#pragma omp parallel for num_threads(num_threads_) schedule(guided, 8)
  for (int i = 0; i < n; i++) {
    Eigen::Vector4f pt = trans_f * src[i];
    int k_index = -1;
    float k_sq_dist = std::numeric_limits<float>::max();
    target_kdtree_->nearestKSearch(pt.data(), 1, &k_index, &k_sq_dist);
    sq_distances_[i] = k_sq_dist;
    correspondences_[i] = k_sq_dist < max_sq ? k_index : -1;
    if (correspondences_[i] < 0) {
      continue;
    }
    const int target_index = correspondences_[i];
    const auto& cov_A = covs_A[i];
    const auto& cov_B = covs_B[target_index];
    Eigen::Matrix4d RCR = cov_B + trans.matrix() * cov_A * trans.matrix().transpose();
    RCR(3, 3) = 1.0;
    mahalanobis_[i] = RCR.inverse();
    mahalanobis_[i](3, 3) = 0.0f;
  }
  (void)tgt;

  // DLIO counts c > 0 (skipping target index 0); we count every valid match.
  num_correspondences_ = 0;
  double sum_sq = 0.0;
  for (int i = 0; i < n; i++) {
    if (correspondences_[i] >= 0) {
      ++num_correspondences_;
      sum_sq += sq_distances_[i];
    }
  }
  fitness_ = num_correspondences_ > 0 ? sum_sq / num_correspondences_ : std::numeric_limits<double>::infinity();
}

double NanoGICP::linearize(const Eigen::Isometry3d& trans, Eigen::Matrix<double, 6, 6>* H,
                           Eigen::Matrix<double, 6, 1>* b) {
  update_correspondences(trans);

  const Points& src = *input_;
  const Points& tgt = *target_;
  const int n = static_cast<int>(src.size());
  double sum_errors = 0.0;
  std::vector<Eigen::Matrix<double, 6, 6>, Eigen::aligned_allocator<Eigen::Matrix<double, 6, 6>>> Hs(num_threads_);
  std::vector<Eigen::Matrix<double, 6, 1>, Eigen::aligned_allocator<Eigen::Matrix<double, 6, 1>>> bs(num_threads_);
  for (int i = 0; i < num_threads_; i++) {
    Hs[i].setZero();
    bs[i].setZero();
  }

#pragma omp parallel for num_threads(num_threads_) reduction(+ : sum_errors) schedule(guided, 8)
  for (int i = 0; i < n; i++) {
    int target_index = correspondences_[i];
    if (target_index < 0) {
      continue;
    }
    const Eigen::Vector4d mean_A = src[i].cast<double>();
    const Eigen::Vector4d mean_B = tgt[target_index].cast<double>();
    const Eigen::Vector4d transed_mean_A = trans * mean_A;
    const Eigen::Vector4d error = mean_B - transed_mean_A;
    sum_errors += error.transpose() * mahalanobis_[i] * error;
    if (H == nullptr || b == nullptr) {
      continue;
    }
    Eigen::Matrix<double, 4, 6> dtdx0 = Eigen::Matrix<double, 4, 6>::Zero();
    dtdx0.block<3, 3>(0, 0) = skewd(transed_mean_A.head<3>());
    dtdx0.block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 4, 6> jlossexp = dtdx0;
    Eigen::Matrix<double, 6, 6> Hi = jlossexp.transpose() * mahalanobis_[i] * jlossexp;
    Eigen::Matrix<double, 6, 1> bi = jlossexp.transpose() * mahalanobis_[i] * error;
    Hs[thread_id()] += Hi;
    bs[thread_id()] += bi;
  }

  if (H && b) {
    H->setZero();
    b->setZero();
    for (int i = 0; i < num_threads_; i++) {
      (*H) += Hs[i];
      (*b) += bs[i];
    }
  }
  return sum_errors;
}

double NanoGICP::compute_error(const Eigen::Isometry3d& trans) {
  const Points& src = *input_;
  const Points& tgt = *target_;
  const int n = static_cast<int>(src.size());
  double sum_errors = 0.0;
#pragma omp parallel for num_threads(num_threads_) reduction(+ : sum_errors) schedule(guided, 8)
  for (int i = 0; i < n; i++) {
    int target_index = correspondences_[i];
    if (target_index < 0) {
      continue;
    }
    const Eigen::Vector4d mean_A = src[i].cast<double>();
    const Eigen::Vector4d mean_B = tgt[target_index].cast<double>();
    const Eigen::Vector4d transed_mean_A = trans * mean_A;
    const Eigen::Vector4d error = mean_B - transed_mean_A;
    sum_errors += error.transpose() * mahalanobis_[i] * error;
  }
  return sum_errors;
}

bool NanoGICP::calculate_covariances(const Points& cloud, const KdTree& kdtree, CovarianceList& covariances,
                                     float& density) {
  const int n = static_cast<int>(cloud.size());
  const int k = k_correspondences_;
  covariances.resize(n);
  float sum_k_sq_distances = 0.0;

#pragma omp parallel for num_threads(num_threads_) schedule(guided, 8) reduction(+ : sum_k_sq_distances)
  for (int i = 0; i < n; i++) {
    std::vector<int> k_indices(k);
    std::vector<float> k_sq_distances(k);
    int found = kdtree.nearestKSearch(cloud[i].data(), k, k_indices.data(), k_sq_distances.data());
    // DLIO assumes k neighbours exist; with fewer, repeat the nearest so the
    // matrix below stays well defined (only happens for clouds smaller than k).
    for (int j = found; j < k; j++) {
      k_indices[j] = k_indices[0];
      k_sq_distances[j] = k_sq_distances[0];
    }

    const int normalization = ((k - 1) * (2 + k)) / 2;
    sum_k_sq_distances += std::accumulate(k_sq_distances.begin() + 1, k_sq_distances.end(), 0.0) / normalization;

    Eigen::Matrix<double, 4, -1> neighbors(4, k);
    for (int j = 0; j < k; j++) {
      neighbors.col(j) = cloud[k_indices[j]].cast<double>();
    }

    neighbors.colwise() -= neighbors.rowwise().mean().eval();
    Eigen::Matrix4d cov = neighbors * neighbors.transpose() / k;

    if (regularization_method_ == RegularizationMethod::NONE) {
      covariances[i] = cov;
    } else if (regularization_method_ == RegularizationMethod::FROBENIUS) {
      double lambda = 1e-3;
      Eigen::Matrix3d C = cov.block<3, 3>(0, 0).cast<double>() + lambda * Eigen::Matrix3d::Identity();
      Eigen::Matrix3d C_inv = C.inverse();
      covariances[i].setZero();
      covariances[i].template block<3, 3>(0, 0) = (C_inv / C_inv.norm()).inverse();
    } else {
      Eigen::JacobiSVD<Eigen::Matrix3d> svd(cov.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
      Eigen::Vector3d values;
      switch (regularization_method_) {
        default:
        case RegularizationMethod::PLANE:
          values = Eigen::Vector3d(1, 1, 1e-3);
          break;
        case RegularizationMethod::MIN_EIG:
          values = svd.singularValues().array().max(1e-3);
          break;
        case RegularizationMethod::NORMALIZED_MIN_EIG:
          values = svd.singularValues() / svd.singularValues().maxCoeff();
          values = values.array().max(1e-3);
          break;
      }
      covariances[i].setZero();
      covariances[i].template block<3, 3>(0, 0) = svd.matrixU() * values.asDiagonal() * svd.matrixV().transpose();
    }
  }

  density = n > 0 ? sum_k_sq_distances / n : 0.f;
  return true;
}

}  // namespace lio
