// src/ik_solver/ik_solver.cpp
#include "ik_solver.h"

#include <iostream>
#include <stdexcept>
#include <cmath>
#include <Eigen/Dense>

// 大头只在 .cpp 引入（避免污染 .h）
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/frames.hpp>
using namespace KDL;

RmKdlIKSolver::~RmKdlIKSolver() = default;

RmKdlIKSolver::RmKdlIKSolver(const std::string& urdf_file, 
                             const std::string& base_link, 
                             const std::string& tip_link, 
                             double lambda, 
                             double alpha)
    : lambda_(lambda), alpha_(alpha), max_iterations_(100),
      pos_tol_(1e-4), rot_tol_(1e-4) 
{
    // Parse URDF and construct KDL chain
    KDL::Tree tree;
    if (!kdl_parser::treeFromFile(urdf_file, tree)) {
        std::cerr << "Failed to load URDF file: " << urdf_file << std::endl;
        throw std::runtime_error("URDF parsing failed");
    }
    if (!tree.getChain(base_link, tip_link, chain_)) {
        std::cerr << "Failed to get KDL chain from " << base_link 
                  << " to " << tip_link << std::endl;
        throw std::runtime_error("KDL chain extraction failed");
    }
    // Instantiate solvers
    fk_solver_ = std::make_unique<ChainFkSolverPos_recursive>(chain_);
    jac_solver_ = std::make_unique<ChainJntToJacSolver>(chain_);

    // sigma_thresh_ = 0.08;  // start damping when s_min < sigma_thresh_
    // lambda_max_   = 0.20;  // maximum damping strength

}

bool RmKdlIKSolver::fk_deg(const KDL::JntArray& q_deg, KDL::Frame& out) const {
    KDL::JntArray q_rad(q_deg.rows());
    for (unsigned i = 0; i < q_deg.rows(); ++i)
        q_rad(i) = q_deg(i) * M_PI / 180.0;  // 若保留“_deg”接口
    return fk_solver_->JntToCart(q_rad, out) >= 0;
}


bool RmKdlIKSolver::fk_rad(const KDL::JntArray& q_rad, KDL::Frame& out) const {
        return fk_solver_->JntToCart(q_rad, out) >= 0;
}

Eigen::VectorXd RmKdlIKSolver::computeSigmaMinGradient(const KDL::JntArray& q_current,
                                                       const Eigen::MatrixXd& J_e,
                                                       const Eigen::MatrixXd& J_pinv)
{
    const int n = q_current.rows();

    // 1) SVD to get v_min
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_e, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXd v_min = svd.matrixV().col(svd.matrixV().cols() - 1);

    // 2) Perturb q along v_min
    KDL::JntArray q_plus = q_current, q_minus = q_current;
    for (int i = 0; i < n; ++i) {
        q_plus(i)  += eps_sigma_ * v_min(i);
        q_minus(i) -= eps_sigma_ * v_min(i);
    }

    // 3) Compute sigma_min at q+ and q-
    KDL::Jacobian jac_plus(n), jac_minus(n);
    jac_solver_->JntToJac(q_plus,  jac_plus);
    jac_solver_->JntToJac(q_minus, jac_minus);

    Eigen::JacobiSVD<Eigen::MatrixXd> svd_p(jac_plus.data,  Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd_m(jac_minus.data, Eigen::ComputeThinU | Eigen::ComputeThinV);

    double smin_p = svd_p.singularValues().tail(1)(0);
    double smin_m = svd_m.singularValues().tail(1)(0);

    // 4) Directional derivative along v_min
    double dir_deriv = (smin_p - smin_m) / (2.0 * eps_sigma_);
    Eigen::VectorXd grad_new = dir_deriv * v_min;

    // 5) EMA smoothing
    if (!grad_sigma_valid_) {
        grad_sigma_cache_ = grad_new;
        grad_sigma_valid_ = true;
    } else {
        grad_sigma_cache_ = beta_sigma_ * grad_new + (1.0 - beta_sigma_) * grad_sigma_cache_;
    }

    // 6) Project into nullspace
    Eigen::MatrixXd N = Eigen::MatrixXd::Identity(n, n) - J_pinv * J_e;
    Eigen::VectorXd qdot_sec = N * (alpha_ * grad_sigma_cache_);

    return qdot_sec;
}


void RmKdlIKSolver::computeSvdDlsPinv(const Eigen::MatrixXd& J,
                                      Eigen::MatrixXd& J_pinv,
                                      double& sigma_min,
                                      double& cond) const
{
    // SVD decomposition: J = U * S * V^T
    // Thin U/V saves flops and matches minimal ranks
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const auto& U = svd.matrixU();              // (m x r)
    const auto& V = svd.matrixV();              // (n x r)
    Eigen::VectorXd S = svd.singularValues();   // (r), sorted descending

    // Spectral diagnostics for adaptation
    const double smax = (S.size() > 0) ? S(0) : 0.0;
    sigma_min = (S.size() > 0) ? S.tail(1)(0) : 0.0;
    cond = (sigma_min > 1e-12) ? (smax / sigma_min) : 1e12;

    // Adaptive damping: ramp lambda^2 as s_min falls below threshold
    double lambda2 = 0.0;
    if (sigma_min < sigma_thresh_) {
        const double r = 1.0 - (sigma_min / std::max(sigma_thresh_, 1e-12));
        lambda2 = (r * r) * (lambda_max_ * lambda_max_);
    }

    // Spectral damped inverse: diag( s_i / (s_i^2 + lambda^2) )
    Eigen::VectorXd Sd_inv = S;
    for (int i = 0; i < S.size(); ++i) {
        const double si = S(i);
        Sd_inv(i) = (si > 1e-12) ? (si / (si * si + lambda2)) : 0.0;
    }

    // Damped pseudoinverse: J^+ = V * Sd_inv * U^T
    J_pinv = V * Sd_inv.asDiagonal() * U.transpose();

    // // debug print; comment out for production
    // std::cout << "[SVD-DLS] smin=" << sigma_min << ", cond=" << cond
    //           << ", lambda^2=" << lambda2 << std::endl;
}

double RmKdlIKSolver::computeManipulability(const KDL::Jacobian& jac) const {
    // Yoshikawa manipulability: w = sqrt(det(J * J^T))
    // We will return w^2 (determinant of JJT) or w depending on needs. Here we compute w^2 for ease.
    // Note: For a 6xN Jacobian (N>=6), J*J^T is 6x6.
    const int task_dim = jac.rows();   // should be 6 (for full pose control)
    Eigen::MatrixXd J_e = jac.data;    // convert KDL::Jacobian to Eigen matrix
    // Compute det(J*J^T). If matrix is not full rank, det could be near 0.
    Eigen::MatrixXd JJt = J_e * J_e.transpose();
    double detJJt = 0.0;
    // Only compute determinant if matrix is square of size task_dim:
    if (JJt.rows() == task_dim) {
        detJJt = JJt.determinant();
    }
    if (detJJt < 0) {
        // Numerical errors could cause slight negative values for det due to precision
        detJJt = 0;
    }
    return detJJt;  // this is w^2 (square of manipulability measure)
}

void RmKdlIKSolver::computeManipulabilityGradient(const KDL::JntArray& q, const double current_w, KDL::JntArray& grad) {
    // Numerical gradient of manipulability (w^2) with respect to each joint angle.
    // current_w is actually w^2 (det(JJ^T)) at the current q.
    const double delta = 1e-5;  // small perturbation (rad)
    const unsigned int n = q.rows();
    grad.resize(n);
    for (size_t i = 0; i < n; ++i) {
        // Copy current joint angles
        KDL::JntArray q_plus = q;
        KDL::JntArray q_minus = q;
        q_plus(i) += delta;
        q_minus(i) -= delta;
        // Compute Jacobians at q_plus and q_minus
        KDL::Jacobian jac_plus(n), jac_minus(n);
        jac_solver_->JntToJac(q_plus, jac_plus);
        jac_solver_->JntToJac(q_minus, jac_minus);
        double w_plus = computeManipulability(jac_plus);
        double w_minus = computeManipulability(jac_minus);
        // Central difference approximation
        double derivative = (w_plus - w_minus) / (2 * delta);
        grad(i) = derivative;
    }
    // We have gradient of w^2. To get gradient of w (if needed), we'd use grad(w) = 0.5 * (1/√(w^2)) * grad(w^2).
    // But since we directly maximize w^2 (monotonic with w), it's okay to use grad of w^2.
    // We will use this gradient as is for secondary task.
}

bool RmKdlIKSolver::solve(const KDL::JntArray& q_init, const KDL::Frame& target, KDL::JntArray& q_out) {
    const size_t n = chain_.getNrOfJoints();
    // Ensure q_out has correct size
    q_out.resize(n);
    // Current joint estimate, start from initial guess
    KDL::JntArray q_current = q_init;

    // Buffers for computations
    KDL::Jacobian jac(n);
    KDL::Frame current_pose;
    bool success = false;

    for (int iter = 0; iter < max_iterations_; ++iter) {
        // Compute forward kinematics for current joints
        fk_solver_->JntToCart(q_current, current_pose);
        // Compute error between current pose and target
        KDL::Twist err_twist = KDL::diff(current_pose, target);  // 6D twist error (target minus current)

        // Check if error is within tolerance
        double pos_err = err_twist.vel.Norm();    // norm of position error
        double rot_err = err_twist.rot.Norm();    // norm of orientation error (angle-axis norm)
        if (pos_err < pos_tol_ && rot_err < rot_tol_) {
            success = true;
            break;  // solution found
        }

        // Compute Jacobian at current configuration
        jac_solver_->JntToJac(q_current, jac);

        // Convert Jacobian to Eigen for matrix operations
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> J_e = jac.data;
        int rows = J_e.rows();   // should be 6
        int cols = J_e.cols();   // number of joints (7)
        
        // Compute damped pseudoinverse: J_pinv = J^T * (J * J^T + lambda^2 I)^{-1}
        // Eigen::MatrixXd JJt = J_e * J_e.transpose();               // 6x6
        // Eigen::MatrixXd identity = Eigen::MatrixXd::Identity(rows, rows);
        // Eigen::MatrixXd invJJt = (JJt + lambda_ * lambda_ * identity).inverse();  // 6x6 inverse
        // Eigen::MatrixXd J_pinv = J_e.transpose() * invJJt;         // pseudoinverse, size: 7x6



        // ===== 1) 构造误差向量（位置 + 降权后的旋转）=====
        Eigen::VectorXd err_vec(6);
        const double P_ROT = 0.8;
        const double W_ROT = 0.8; // 旋转误差权重
        for (int i = 0; i < 3; ++i) err_vec(i)   = P_ROT * err_twist.vel[i];
        for (int i = 0; i < 3; ++i) err_vec(i+3) = W_ROT * err_twist.rot[i];

        // ===== 2) 伪逆 + 近奇异守卫（只在奇异时降速/降权）=====
        Eigen::MatrixXd J_pinv;
        double sigma_min = 0.0, cond = 1.0;
        computeSvdDlsPinv(J_e, J_pinv, sigma_min, cond);

        // 近奇异时放大阻尼或整体降增益（任一其一即可；这里用整体scale）
        double scale_sing = 1.0;
        if (sigma_min < 0.05)      scale_sing = 0.4;   // 奇异很近
        else if (sigma_min < 0.10) scale_sing = 0.7;   // 接近奇异
        Eigen::VectorXd qdot_primary = scale_sing * (J_pinv * err_vec);

        // ===== 3) 零空间二次任务：拉回上一帧解，抑制多解抖动 =====
        // q_prev 用“上一帧命令/求解初值”即可（你传进来的 q_init）
        Eigen::VectorXd q_prev(cols), q_cur(cols);
        for (size_t i = 0; i < n; ++i) { q_prev(i) = q_init(i); q_cur(i) = q_current(i); }

        const double K_NS = 0.5; // 0.1~0.9 可调，越大越“粘着上一帧”
        Eigen::VectorXd qdot_null_raw = -K_NS * (q_cur - q_prev);

        // 投影到零空间
        Eigen::MatrixXd I_n = Eigen::MatrixXd::Identity(cols, cols);
        Eigen::MatrixXd N   = I_n - J_pinv * J_e;
        Eigen::VectorXd qdot_sec = N * qdot_null_raw;

        // ===== 4) 合成 =====
        Eigen::VectorXd qdot = qdot_primary + qdot_sec;



        // Step length: we can use a factor <1 to ensure small step (for stability)
        double step_scale = 0.9;
        // (Optional: limit maximum joint step here if needed for stability)
        // Update joints: q_next = q_current + qdot * step_scale
        KDL::JntArray q_next(n);
        for (size_t i = 0; i < n; ++i) {
            q_next(i) = q_current(i) + step_scale * qdot(i);
        }

        q_current = q_next;  // move to next iteration
    }

    q_out = q_current;

    for (size_t i=0;i<n;++i) {
    if (std::abs(q_current(i) - q_init(i)) > 1.0) { // 1.2 rad ≈ 68°
        // 若某轴变化太大且末端几乎没动，放弃这个 IK 解或把该轴设为 q_init
        q_current(i) = q_init(i);
    }
}


    return success;
}
