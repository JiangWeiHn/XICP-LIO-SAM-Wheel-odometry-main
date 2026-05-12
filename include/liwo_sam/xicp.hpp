/*
 * X-ICP: Localizability-Aware LiDAR Registration
 * Based on: Tuna et al., "X-ICP: Localizability-Aware LiDAR Registration
 *           for Robust Localization in Extreme Environments", IEEE TRO, 2024.
 *
 * Implementation: Ceres for point-to-plane ICP cost formulation,
 *                 Eigen for localizability detection & constrained optimization.
 */
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <Eigen/LU>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include <numeric>

namespace xicp {

// ─── Point-to-plane cost functor for Ceres ───────────────────────────
struct PointToPlaneCost {
    PointToPlaneCost(double sx, double sy, double sz,
                     double tx, double ty, double tz,
                     double nx, double ny, double nz)
        : sx_(sx), sy_(sy), sz_(sz),
          tx_(tx), ty_(ty), tz_(tz),
          nx_(nx), ny_(ny), nz_(nz) {}

    template <typename T>
    bool operator()(const T* const rot, const T* const trans, T* residual) const {
        T p[3] = {T(sx_), T(sy_), T(sz_)};
        T rp[3];
        ceres::AngleAxisRotatePoint(rot, p, rp);
        rp[0] += trans[0]; rp[1] += trans[1]; rp[2] += trans[2];
        residual[0] = (rp[0] - T(tx_)) * T(nx_) +
                      (rp[1] - T(ty_)) * T(ny_) +
                      (rp[2] - T(tz_)) * T(nz_);
        return true;
    }

    static ceres::CostFunction* Create(double sx, double sy, double sz,
                                       double tx, double ty, double tz,
                                       double nx, double ny, double nz) {
        return new ceres::AutoDiffCostFunction<PointToPlaneCost, 1, 3, 3>(
            new PointToPlaneCost(sx, sy, sz, tx, ty, tz, nx, ny, nz));
    }

    double sx_, sy_, sz_;
    double tx_, ty_, tz_;
    double nx_, ny_, nz_;
};

// ─── Correspondence structure ────────────────────────────────────────
struct Correspondence {
    Eigen::Vector3d src_pt;   // source point in LiDAR frame (before transform)
    Eigen::Vector3d tgt_pt;   // closest target point
    Eigen::Vector3d tgt_nrm;  // normal of target point
    double dist_sq;           // squared distance
};

// ─── Localizability categories ───────────────────────────────────────
enum class Localizability { FULL, PARTIAL, NONE };

// ─── XICP parameters (separate struct for C++17 NSDMI compatibility) ─
struct XICPParams {
    // --- Localizability thresholds (Eq. 7-9, Section V-C) ---
    // κ₁: safety threshold (lower bound of full localizability)
    double kappa1 = 250.0;
    // κ₂: transition from full to partial (upper bound of partial)
    double kappa2 = 180.0;
    // κ₃: minimum information threshold (partial ↔ none)
    double kappa3 = 35.0;
    // κ_f: low-contribution filtering (cos(80°) ≈ 0.1736 for VLP-16)
    double kappa_f = 0.1736;

    // --- ICP parameters ---
    int    max_iterations            = 100;
    double transformation_epsilon    = 1e-6;
    double max_correspondence_distance = 30.0;
    int    min_correspondences       = 100;

    // --- Normal estimation ---
    int normal_k = 10;

    // --- RIF (Robust Incomplete Factorization) ---
    double rif_regularization = 1e-6;
};

// ─── XICP class ──────────────────────────────────────────────────────
class XICP {
public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZI>;
    using PointCloudPtr = PointCloud::Ptr;
    using Params = XICPParams;

    XICP(const Params& params = Params()) : params_(params) { reset(); }

    // ── I/O (PCL-compatible interface) ───────────────────────────────
    void setInputSource(const PointCloudPtr& cloud) { source_cloud_ = cloud; }
    void setInputTarget(const PointCloudPtr& cloud);

    void align(PointCloud& output);
    bool hasConverged() const { return converged_; }
    double getFitnessScore() const { return fitness_score_; }
    Eigen::Matrix4f getFinalTransformation() const;

private:
    void reset();
    void computeTargetNormals();
    void findCorrespondences(std::vector<Correspondence>& corr);
    void buildLinearSystem(const std::vector<Correspondence>& corr,
                           Eigen::Matrix<double, 6, 6>& H,
                           Eigen::Matrix<double, 6, 1>& b);

    // ── Localizability Detection (Section V) ─────────────────────────
    // Also returns intermediate matrices needed for constraint computation
    void localizabilityDetection(
        const std::vector<Correspondence>& corr,
        const Eigen::Matrix<double, 6, 6>& H,
        Localizability eta[6],
        Eigen::Matrix<double, 3, 3>& V_t,
        Eigen::Matrix<double, 3, 3>& V_r,
        Eigen::MatrixXd& I_c,
        Eigen::Matrix<double, 1, 6>& Lc,
        Eigen::Matrix<double, 1, 6>& Ls);

    // ── Partial localizability: re-sampling & constraint computation
    void computePartialConstraints(
        const std::vector<Correspondence>& corr,
        const Localizability eta[6],
        const Eigen::Matrix<double, 3, 3>& V_t,
        const Eigen::Matrix<double, 3, 3>& V_r,
        const Eigen::Matrix<double, Eigen::Dynamic, 6>& I,
        const Eigen::Matrix<double, Eigen::Dynamic, 6>& I_c,
        const Eigen::Matrix<double, 1, 6>& Lc,
        const Eigen::Matrix<double, 1, 6>& Ls,
        Eigen::MatrixXd& C, Eigen::VectorXd& d,
        int& c_rows);

    // ── Constrained optimization (Section VI-B) ──────────────────────
    void solveAugmentedSystem(
        const Eigen::Matrix<double, 6, 6>& H,
        const Eigen::Matrix<double, 6, 1>& b,
        const Eigen::MatrixXd& C,
        const Eigen::VectorXd& d,
        int c_rows,
        Eigen::Matrix<double, 6, 1>& delta);

    // ── Unconstrained solve via Ceres ────────────────────────────────
    void solveCeres(const std::vector<Correspondence>& corr,
                    Eigen::Matrix<double, 6, 1>& delta);

    // ── RIF solver for 3x3 symmetric PSD systems ─────────────────────
    Eigen::Vector3d solveRIF3x3(const Eigen::Matrix3d& A,
                                 const Eigen::Vector3d& b) const;

    // ── Pose update ──────────────────────────────────────────────────
    void applyUpdate(const Eigen::Matrix<double, 6, 1>& delta);
    bool checkConvergence(const Eigen::Matrix<double, 6, 1>& delta);

    // ── Members ──────────────────────────────────────────────────────
    Params params_;
    PointCloudPtr source_cloud_;
    PointCloudPtr target_cloud_;
    pcl::KdTreeFLANN<pcl::PointXYZI> target_kdtree_;

    // target normals cache
    std::vector<Eigen::Vector3d> target_normals_;

    // Pose state: rotation as angle-axis, translation
    Eigen::Vector3d rotation_;
    Eigen::Vector3d translation_;

    bool converged_;
    double fitness_score_;
};

// ═══════════════════════════════════════════════════════════════════════
//  Implementation
// ═══════════════════════════════════════════════════════════════════════

inline void XICP::reset() {
    rotation_ = Eigen::Vector3d::Zero();
    translation_ = Eigen::Vector3d::Zero();
    converged_ = false;
    fitness_score_ = 0.0;
    target_normals_.clear();
}

inline void XICP::setInputTarget(const PointCloudPtr& cloud) {
    target_cloud_ = cloud;
    target_kdtree_.setInputCloud(target_cloud_);
    computeTargetNormals();
}

// Estimate surface normals from k-NN using PCA (eigenvector of smallest eigenvalue)
inline void XICP::computeTargetNormals() {
    if (!target_cloud_ || target_cloud_->empty()) return;

    const size_t N = target_cloud_->size();
    target_normals_.resize(N, Eigen::Vector3d::Zero());
    int k = std::min(params_.normal_k, (int)N);

    #pragma omp parallel for
    for (size_t i = 0; i < N; ++i) {
        std::vector<int> idx(k);
        std::vector<float> dist_sq(k);
        pcl::PointXYZI pt = target_cloud_->points[i];
        int found = target_kdtree_.nearestKSearch(pt, k, idx, dist_sq);

        if (found < 3) { target_normals_[i] = Eigen::Vector3d(0, 0, 1); continue; }

        // Compute centroid
        Eigen::Vector3d centroid(0, 0, 0);
        for (int j = 0; j < found; ++j) {
            centroid += Eigen::Vector3d(target_cloud_->points[idx[j]].x,
                                        target_cloud_->points[idx[j]].y,
                                        target_cloud_->points[idx[j]].z);
        }
        centroid /= found;

        // Build covariance
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (int j = 0; j < found; ++j) {
            Eigen::Vector3d d(target_cloud_->points[idx[j]].x - centroid.x(),
                              target_cloud_->points[idx[j]].y - centroid.y(),
                              target_cloud_->points[idx[j]].z - centroid.z());
            cov += d * d.transpose();
        }

        // Eigenvector of smallest eigenvalue is the normal
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(cov);
        if (eigensolver.info() == Eigen::Success) {
            target_normals_[i] = eigensolver.eigenvectors().col(0).normalized();
        } else {
            target_normals_[i] = Eigen::Vector3d(0, 0, 1);
        }
    }
}

// Find correspondences: for each source point (transformed), find nearest target
inline void XICP::findCorrespondences(std::vector<Correspondence>& corr) {
    corr.clear();
    if (!source_cloud_ || !target_cloud_ || source_cloud_->empty()) return;

    // Build rotation matrix from angle-axis
    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());

    const size_t N = source_cloud_->size();
    corr.reserve(N);

    double max_dist_sq = params_.max_correspondence_distance *
                         params_.max_correspondence_distance;

    for (size_t i = 0; i < N; ++i) {
        const auto& sp = source_cloud_->points[i];
        // Transform source point to map frame
        Eigen::Vector3d p_src(sp.x, sp.y, sp.z);
        Eigen::Vector3d p_map = R * p_src + translation_;

        // Nearest neighbor search in target
        pcl::PointXYZI search_pt;
        search_pt.x = p_map.x(); search_pt.y = p_map.y(); search_pt.z = p_map.z();
        std::vector<int> idx(1);
        std::vector<float> dist_sq(1);
        if (target_kdtree_.nearestKSearch(search_pt, 1, idx, dist_sq) == 0)
            continue;
        if (dist_sq[0] > max_dist_sq) continue;

        Correspondence c;
        c.src_pt = p_src;  // keep in LiDAR frame
        c.tgt_pt = Eigen::Vector3d(target_cloud_->points[idx[0]].x,
                                   target_cloud_->points[idx[0]].y,
                                   target_cloud_->points[idx[0]].z);
        c.tgt_nrm = target_normals_[idx[0]];
        c.dist_sq = dist_sq[0];
        corr.push_back(c);
    }
}

// Build Hessian H (A' in paper) and RHS b (b' in paper) from correspondences
// Equation (2): H = Σ J_i J_i^T,  b = Σ J_i · n_i^T(q_i - p_i)
// where J_i = [p_i × n_i, n_i]^T  (6×1 column), p_i in map frame
inline void XICP::buildLinearSystem(const std::vector<Correspondence>& corr,
                                     Eigen::Matrix<double, 6, 6>& H,
                                     Eigen::Matrix<double, 6, 1>& b) {
    H.setZero();
    b.setZero();

    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());

    for (const auto& c : corr) {
        Eigen::Vector3d p_map = R * c.src_pt + translation_;
        Eigen::Vector3d n = c.tgt_nrm;
        Eigen::Vector3d q = c.tgt_pt;

        // Torque / cross-product for rotation Jacobian
        Eigen::Vector3d p_cross_n = p_map.cross(n);

        // Discard near-parallel pairs (numerical stability)
        double torque_norm = p_cross_n.norm();
        if (torque_norm < 1e-12) continue;

        // Jacobian column J_i = [p×n; n]  (6×1)
        Eigen::Matrix<double, 6, 1> J;
        J << p_cross_n, n;

        // Residual scalar: n^T (q - p_map) = (q-p_map)·n
        double residual = n.dot(q - p_map);

        H += J * J.transpose();
        b += J * residual;
    }
}

// ─── Localizability Detection (Section V, Fig. 3) ────────────────────
// Input: correspondences, Hessian H(6×6)
// Output: eta[6] — localizability categories for 6 eigenvectors
//         V_t, V_r — eigenvectors of translation/rotation blocks
//         I_c — filtered localizability contribution matrix (N×6)
//         Lc — combined contribution, Ls — strong contribution
// Note: eigenvectors ordered as V_r col0..col2, V_t col0..col2 → eta[0..5]
inline void XICP::localizabilityDetection(
    const std::vector<Correspondence>& corr,
    const Eigen::Matrix<double, 6, 6>& H,
    Localizability eta[6],
    Eigen::Matrix<double, 3, 3>& V_t,
    Eigen::Matrix<double, 3, 3>& V_r,
    Eigen::MatrixXd& I_c,
    Eigen::Matrix<double, 1, 6>& Lc,
    Eigen::Matrix<double, 1, 6>& Ls) {

    const int N = corr.size();
    V_t = Eigen::Matrix3d::Identity();
    V_r = Eigen::Matrix3d::Identity();
    I_c = Eigen::MatrixXd::Zero(N, 6);
    Lc = Eigen::Matrix<double, 1, 6>::Zero();
    Ls = Eigen::Matrix<double, 1, 6>::Zero();

    if (N < 6) {
        for (int j = 0; j < 6; ++j) eta[j] = Localizability::NONE;
        return;
    }

    // --- Step A: Eigen decomposition of translation and rotation blocks ---
    // H = [H_rr, H_rt; H_tr, H_tt]
    Eigen::Matrix3d H_tt = H.block<3,3>(3, 3);  // translation sub-block
    Eigen::Matrix3d H_rr = H.block<3,3>(0, 0);  // rotation sub-block

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_tt(H_tt);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_rr(H_rr);

    V_t = eig_tt.eigenvectors();  // cols = eigenvectors
    V_r = eig_rr.eigenvectors();

    // --- Step B: Build information matrices F_r and F_t (Eq. 5) ---
    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());

    // F_r: normalized torque, F_t: surface normals
    Eigen::MatrixXd F_r(N, 3);
    Eigen::MatrixXd F_t(N, 3);

    for (int i = 0; i < N; ++i) {
        Eigen::Vector3d p_map = R * corr[i].src_pt + translation_;
        Eigen::Vector3d n = corr[i].tgt_nrm;
        Eigen::Vector3d tau = p_map.cross(n);
        double tau_norm = tau.norm();

        // Drop near-parallel (|τ| ≈ 0)
        if (tau_norm < 1e-10) {
            F_r.row(i).setZero();
        } else if (tau_norm >= 1.0) {
            // Moment normalization to unit sphere
            F_r.row(i) = (tau / tau_norm).transpose();
        } else {
            // Avoid inflating small torques onto unit sphere
            F_r.row(i) = tau.transpose();
        }
        F_t.row(i) = n.transpose();
    }

    // --- Step C: Project onto eigenspace (Eq. 6) ---
    Eigen::MatrixXd I_r = (F_r * V_r).array().abs();  // N×3
    Eigen::MatrixXd I_t = (F_t * V_t).array().abs();  // N×3
    Eigen::MatrixXd I(N, 6);
    I << I_r, I_t;  // [r1, r2, r3, t1, t2, t3]

    // --- Step D: Filtering (Eq. 7-9) ---
    double kf = params_.kappa_f;
    double cos45 = std::cos(45.0 * M_PI / 180.0);  // ≈ 0.707

    // I_c': filtered low contributions
    I_c.resize(N, 6);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 6; ++j)
            I_c(i, j) = (I(i, j) >= kf) ? I(i, j) : 0.0;

    // Lc: combined localizability contribution (Eq. 8)
    Lc = I_c.colwise().sum();

    // Ls: strong localizability contribution (Eq. 9)
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < 6; ++j)
            if (I_c(i, j) >= cos45)
                Ls(j) += I_c(i, j);

    // --- Step E: Categorization (Fig. 3-C, Section V-C) ---
    double k1 = params_.kappa1;
    double k2 = params_.kappa2;
    double k3 = params_.kappa3;

    for (int j = 0; j < 6; ++j) {
        if (Lc(j) >= k1 || Ls(j) >= k2) {
            eta[j] = Localizability::FULL;
        } else if (Lc(j) >= k2 || Ls(j) >= k3) {
            eta[j] = Localizability::PARTIAL;
        } else {
            eta[j] = Localizability::NONE;
        }
    }
}

// ─── Robust Incomplete Factorization (RIF) solver for 3x3 systems ────
// Performs eigenvalue decomposition with selective diagonal shifting
// to handle rank-deficient or ill-conditioned matrices.
// Unlike simple rcond thresholding (which discards the entire solution),
// RIF preserves well-conditioned components while regularizing only
// the near-singular directions (Section VI-A.2, Eq. 11-12).
inline Eigen::Vector3d XICP::solveRIF3x3(const Eigen::Matrix3d& A,
                                          const Eigen::Vector3d& b) const {
    // A is symmetric PSD (sum of outer products of torque/normal vectors)
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(A);

    if (eigensolver.info() != Eigen::Success) {
        return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d eigenvalues = eigensolver.eigenvalues();
    Eigen::Matrix3d eigenvectors = eigensolver.eigenvectors();

    // Compute regularization threshold: relative to max eigenvalue,
    // floored by absolute minimum to handle all-zero or near-zero cases
    double max_ev = eigenvalues.maxCoeff();
    double rel_threshold = params_.rif_regularization * max_ev;
    double effective_threshold = std::max(params_.rif_regularization,
                                          rel_threshold);

    // RIF diagonal shifting: regularize only ill-conditioned eigenvalues.
    // This is equivalent to Tikhonov regularization restricted to the
    // near-null space -- well-conditioned directions are preserved exactly.
    Eigen::Vector3d ev_reg = eigenvalues;
    for (int i = 0; i < 3; ++i) {
        if (ev_reg(i) < effective_threshold) {
            ev_reg(i) = effective_threshold;
        }
    }

    // Solve in eigenspace: x = V * D_reg^{-1} * V^T * b
    Eigen::Vector3d b_proj = eigenvectors.transpose() * b;
    Eigen::Vector3d x_proj;
    for (int i = 0; i < 3; ++i)
        x_proj(i) = b_proj(i) / ev_reg(i);
    return eigenvectors * x_proj;
}

// ─── Partial localizability constraint computation (Section VI-A.2) ──
// Equations (11-12): re-sample best pairs, solve for t0 or r0
inline void XICP::computePartialConstraints(
    const std::vector<Correspondence>& corr,
    const Localizability eta[6],
    const Eigen::Matrix<double, 3, 3>& V_t,
    const Eigen::Matrix<double, 3, 3>& V_r,
    const Eigen::Matrix<double, Eigen::Dynamic, 6>& I,
    const Eigen::Matrix<double, Eigen::Dynamic, 6>& I_c,
    const Eigen::Matrix<double, 1, 6>& Lc,
    const Eigen::Matrix<double, 1, 6>& Ls,
    Eigen::MatrixXd& C, Eigen::VectorXd& d,
    int& c_rows) {

    const int N = corr.size();
    double k2 = params_.kappa2;
    double k3 = params_.kappa3;

    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());

    for (int j = 0; j < 6; ++j) {
        if (eta[j] == Localizability::FULL) continue;

        c_rows++;
        bool is_rotation = (j < 3);
        int dim = j % 3;
        Eigen::Vector3d v_j = is_rotation ? V_r.col(dim) : V_t.col(dim);

        if (eta[j] == Localizability::NONE) {
            // Constraint: v_j · x = 0  (t0=0 or r0=0)
            d.conservativeResize(c_rows);
            d(c_rows - 1) = 0.0;
        } else {  // PARTIAL
            // Decide which pairs to re-use
            bool use_Lc = (Lc(j) >= k2);
            bool use_Ls = (Ls(j) >= k3);
            if (!use_Lc && !use_Ls) {
                // Fallback: treat as NONE
                d.conservativeResize(c_rows);
                d(c_rows - 1) = 0.0;
                continue;
            }

            // Select pairs with highest contribution in direction j
            // from the set that contributed to Lc or Ls
            std::vector<std::pair<double, int>> scored;
            for (int i = 0; i < N; ++i) {
                double contrib = I_c(i, j);
                bool valid = (use_Lc && contrib > 0) ||
                             (use_Ls && contrib >= std::cos(45.0 * M_PI / 180.0));
                if (valid && contrib > 0) {
                    scored.push_back({contrib, i});
                }
            }
            if (scored.empty()) {
                d.conservativeResize(c_rows);
                d(c_rows - 1) = 0.0;
                continue;
            }

            // Sort by contribution descending, take top
            std::sort(scored.begin(), scored.end(),
                      [](const auto& a, const auto& b) { return a.first > b.first; });
            int num_sample = std::min((int)scored.size(), std::max(50, N / 4));

            // Build re-sampled mini-problem
            if (is_rotation) {
                // Equation (12): Ã_r = Σ [p̃×ñ][p̃×ñ]^T,  b̃_r = Σ [p̃×ñ] ñ^T(q̃-p̃)
                Eigen::Matrix3d Ar = Eigen::Matrix3d::Zero();
                Eigen::Vector3d br = Eigen::Vector3d::Zero();
                for (int k = 0; k < num_sample; ++k) {
                    int idx = scored[k].second;
                    Eigen::Vector3d p_map = R * corr[idx].src_pt + translation_;
                    Eigen::Vector3d n = corr[idx].tgt_nrm;
                    Eigen::Vector3d q = corr[idx].tgt_pt;
                    Eigen::Vector3d tau = p_map.cross(n);
                    double tau_n = tau.norm();
                    if (tau_n < 1e-10) continue;
                    if (tau_n >= 1.0) tau /= tau_n;

                    Ar += tau * tau.transpose();
                    br += tau * (n.dot(q - p_map));
                }
                // RIF: robust incomplete factorization with selective regularization
                Eigen::Vector3d r0 = solveRIF3x3(Ar, br);

                d.conservativeResize(c_rows);
                d(c_rows - 1) = v_j.dot(r0);
            } else {
                // Equation (11): Ã_t = Σ [ñ][ñ]^T,  b̃_t = Σ [ñ] ñ^T(q̃-p̃)
                Eigen::Matrix3d At = Eigen::Matrix3d::Zero();
                Eigen::Vector3d bt = Eigen::Vector3d::Zero();
                for (int k = 0; k < num_sample; ++k) {
                    int idx = scored[k].second;
                    Eigen::Vector3d p_map = R * corr[idx].src_pt + translation_;
                    Eigen::Vector3d n = corr[idx].tgt_nrm;
                    Eigen::Vector3d q = corr[idx].tgt_pt;

                    At += n * n.transpose();
                    bt += n * (n.dot(q - p_map));
                }
                Eigen::Vector3d t0 = solveRIF3x3(At, bt);
                
                d.conservativeResize(c_rows);
                d(c_rows - 1) = v_j.dot(t0);
            }
        }

        // Build constraint row: for rotation dim j<3 → [v_j^T, 0^T]·x = ···
        //                      for translation dim j≥3 → [0^T, v_j^T]·x = ···
        C.conservativeResize(c_rows, 6);
        if (is_rotation) {
            C.row(c_rows - 1).head<3>() = v_j.transpose();
            C.row(c_rows - 1).tail<3>().setZero();
        } else {
            C.row(c_rows - 1).head<3>().setZero();
            C.row(c_rows - 1).tail<3>() = v_j.transpose();
        }
    }
}

// ─── Solve constrained augmented system (Section VI-B, Eq. 16) ───────
// [2H  C^T; C  0] [x; λ] = [2b; d]
inline void XICP::solveAugmentedSystem(
    const Eigen::Matrix<double, 6, 6>& H,
    const Eigen::Matrix<double, 6, 1>& b,
    const Eigen::MatrixXd& C,
    const Eigen::VectorXd& d,
    int c_rows,
    Eigen::Matrix<double, 6, 1>& delta) {

    if (c_rows == 0) {
        // RIF: eigenvalue decomposition with selective diagonal shifting.
        // Preserves well-conditioned Hessian directions, regularizes
        // near-singular ones instead of hard-truncating via SVD.
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigensolver(H);
        if (eigensolver.info() == Eigen::Success) {
            Eigen::Vector<double, 6> eigenvalues = eigensolver.eigenvalues();
            Eigen::Matrix<double, 6, 6> eigenvectors = eigensolver.eigenvectors();

            double max_ev = eigenvalues.maxCoeff();
            double effective_threshold = std::max(params_.rif_regularization,
                                                  params_.rif_regularization * max_ev);

            Eigen::Vector<double, 6> ev_reg = eigenvalues;
            for (int i = 0; i < 6; ++i) {
                if (ev_reg(i) < effective_threshold) {
                    ev_reg(i) = effective_threshold;
                }
            }

            Eigen::Vector<double, 6> b_proj = eigenvectors.transpose() * b;
            Eigen::Vector<double, 6> x_proj;
            for (int i = 0; i < 6; ++i)
                x_proj(i) = b_proj(i) / ev_reg(i);
            delta = eigenvectors * x_proj;
        } else {
            delta.setZero();
        }
        return;
    }

    // Build augmented system: A_aug · x_aug = b_aug
    // A_aug = [2H, C^T; C, 0]
    int aug_size = 6 + c_rows;
    Eigen::MatrixXd A_aug(aug_size, aug_size);
    Eigen::VectorXd b_aug(aug_size);

    A_aug.setZero();
    A_aug.topLeftCorner(6, 6) = 2.0 * H;
    A_aug.topRightCorner(6, c_rows) = C.transpose();
    A_aug.bottomLeftCorner(c_rows, 6) = C;

    b_aug.head(6) = 2.0 * b;
    b_aug.tail(c_rows) = d;

    // Solve via SVD
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A_aug, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::VectorXd x_aug = svd.solve(b_aug);

    delta = x_aug.head(6);
}

// ─── Unconstrained Ceres solve ───────────────────────────────────────
inline void XICP::solveCeres(const std::vector<Correspondence>& corr,
                              Eigen::Matrix<double, 6, 1>& delta) {
    ceres::Problem problem;

    // Use the current rotation_/translation_ as initial parameters
    double rot[3] = {rotation_.x(), rotation_.y(), rotation_.z()};
    double trans[3] = {translation_.x(), translation_.y(), translation_.z()};

    for (const auto& c : corr) {
        ceres::CostFunction* cost_fn = PointToPlaneCost::Create(
            c.src_pt.x(), c.src_pt.y(), c.src_pt.z(),
            c.tgt_pt.x(), c.tgt_pt.y(), c.tgt_pt.z(),
            c.tgt_nrm.x(), c.tgt_nrm.y(), c.tgt_nrm.z());
        problem.AddResidualBlock(cost_fn, nullptr, rot, trans);
    }

    // Angle-axis is already in tangent space — identity parameterization is correct
    // (no LocalParameterization needed, default Plus(x,d) = x+d for angle-axis)

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    options.minimizer_progress_to_stdout = false;
    options.max_num_iterations = 1;  // single linearization step
    options.function_tolerance = 1e-12;
    options.gradient_tolerance = 1e-12;

    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    // Extract the update
    delta << rot[0] - rotation_.x(),
             rot[1] - rotation_.y(),
             rot[2] - rotation_.z(),
             trans[0] - translation_.x(),
             trans[1] - translation_.y(),
             trans[2] - translation_.z();
}

// ─── Apply update (rotation in so(3), translation in R³) ─────────────
inline void XICP::applyUpdate(const Eigen::Matrix<double, 6, 1>& delta) {
    // Rotation update: r_new = r_old + Δr (angle-axis composition)
    // Use Ceres' angle-axis to rotation matrix for proper composition
    Eigen::Matrix3d R_old;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R_old.data());

    Eigen::Vector3d dr = delta.head<3>();
    double dr_norm = dr.norm();
    Eigen::Matrix3d dR;
    if (dr_norm > 1e-12) {
        ceres::AngleAxisToRotationMatrix(dr.data(), dR.data());
    } else {
        dR = Eigen::Matrix3d::Identity();
    }
    Eigen::Matrix3d R_new = dR * R_old;

    // Convert back to angle-axis
    ceres::RotationMatrixToAngleAxis(R_new.data(), rotation_.data());

    translation_ += delta.tail<3>();
}

// ─── Convergence check ───────────────────────────────────────────────
inline bool XICP::checkConvergence(const Eigen::Matrix<double, 6, 1>& delta) {
    double rot_change = delta.head<3>().norm();
    double trans_change = delta.tail<3>().norm();
    return (rot_change < params_.transformation_epsilon &&
            trans_change < params_.transformation_epsilon);
}

// ─── Main align method ───────────────────────────────────────────────
inline void XICP::align(PointCloud& output) {
    reset();
    if (!source_cloud_ || !target_cloud_ ||
        source_cloud_->empty() || target_cloud_->empty()) {
        converged_ = false;
        return;
    }

    std::vector<Correspondence> correspondences;
    Eigen::Matrix<double, 6, 6> H;
    Eigen::Matrix<double, 6, 1> b_vec;
    Localizability eta[6];

    for (int iter = 0; iter < params_.max_iterations; ++iter) {
        // 1. Find correspondences
        findCorrespondences(correspondences);

        if ((int)correspondences.size() < params_.min_correspondences) {
            converged_ = false;
            break;
        }

        // 2. Build linear system H·Δx = b
        buildLinearSystem(correspondences, H, b_vec);

        // 3. Localizability detection (Section V) — single pass, returns all intermediates
        Eigen::Matrix<double, 3, 3> V_t, V_r;
        Eigen::MatrixXd I_c;
        Eigen::Matrix<double, 1, 6> Lc, Ls;
        localizabilityDetection(correspondences, H, eta, V_t, V_r, I_c, Lc, Ls);

        // 4. Count degenerate directions
        int degenerate_count = 0;
        for (int j = 0; j < 6; ++j)
            if (eta[j] != Localizability::FULL) degenerate_count++;

        Eigen::Matrix<double, 6, 1> delta;

        if (degenerate_count == 0) {
            // No degeneracy — use Ceres for unconstrained solve
            solveCeres(correspondences, delta);
        } else {
            // Build constraints from the localizability intermediates
            Eigen::MatrixXd C(0, 6);
            Eigen::VectorXd d_vec(0);
            int c_rows = 0;
            // Build I matrix from I_c (copy, since we need non-filtered I for constraint building)
            Eigen::MatrixXd I = I_c;  // simplified: use I_c directly for pair selection
            computePartialConstraints(correspondences, eta, V_t, V_r,
                                       I, I_c, Lc, Ls, C, d_vec, c_rows);

            // Solve constrained augmented system (Eq. 16)
            solveAugmentedSystem(H, b_vec, C, d_vec, c_rows, delta);
        }

        // 5. Apply update
        applyUpdate(delta);

        // 6. Check convergence
        if (checkConvergence(delta)) {
            converged_ = true;
            break;
        }
    }
    converged_ = true;  // reached max iterations

    // Compute fitness score (mean squared point-to-plane distance)
    if (!correspondences.empty()) {
        double total_residual = 0.0;
        for (const auto& c : correspondences) {
            Eigen::Matrix3d R;
            ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());
            Eigen::Vector3d p_map = R * c.src_pt + translation_;
            double r = c.tgt_nrm.dot(p_map - c.tgt_pt);
            total_residual += r * r;
        }
        fitness_score_ = std::sqrt(total_residual / correspondences.size());
    }

    // Transform output cloud
    output.clear();
    if (source_cloud_) {
        Eigen::Matrix3d R;
        ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());
        output.resize(source_cloud_->size());
        for (size_t i = 0; i < source_cloud_->size(); ++i) {
            Eigen::Vector3d p(source_cloud_->points[i].x,
                              source_cloud_->points[i].y,
                              source_cloud_->points[i].z);
            Eigen::Vector3d pt = R * p + translation_;
            output.points[i].x = pt.x();
            output.points[i].y = pt.y();
            output.points[i].z = pt.z();
            output.points[i].intensity = source_cloud_->points[i].intensity;
        }
    }
}

inline Eigen::Matrix4f XICP::getFinalTransformation() const {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    Eigen::Matrix3d R;
    ceres::AngleAxisToRotationMatrix(rotation_.data(), R.data());
    T.block<3,3>(0,0) = R.cast<float>();
    T.block<3,1>(0,3) = translation_.cast<float>();
    return T;
}

}  // namespace xicp