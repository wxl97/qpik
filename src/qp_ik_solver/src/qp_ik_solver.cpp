#include "qp_ik_solver.h"

#include <iostream>
#include <random>
#include <limits>
#include <algorithm>
#include <cmath>

#include <Eigen/SVD>

QpIkSolver::QpIkSolver(const KDL::Chain& chain,
                       const KDL::JntArray& home_config,
                       double max_reach)
    : chain_(chain),
      home_config_(home_config),
      max_reach_(max_reach) {

    int n = chain_.getNrOfJoints();
    fk_  = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);

    min_q_.resize(n);
    max_q_.resize(n);
    min_q_.setConstant(-M_PI);
    max_q_.setConstant(M_PI);
    has_joint_limits_ = true;

    W_.setZero();
    W_.diagonal() << w_pos_, w_pos_, w_pos_, w_rot_, w_rot_, w_rot_;
}

void QpIkSolver::setJointLimits(const KDL::JntArray& min_q,
                               const KDL::JntArray& max_q) {
    int n = min_q.rows();
    min_q_.resize(n);
    max_q_.resize(n);
    for (int i = 0; i < n; ++i) {
        min_q_(i) = min_q(i);
        max_q_(i) = max_q(i);
    }
    has_joint_limits_ = true;
}

bool QpIkSolver::isTargetReachable(const KDL::Frame& target) const {
    double d = std::sqrt(
        target.p.x()*target.p.x() +
        target.p.y()*target.p.y() +
        target.p.z()*target.p.z());
    return d <= max_reach_ * 0.95;
}

bool QpIkSolver::fk_rad(const KDL::JntArray& q,
                        KDL::Frame& out)
{
    if (!fk_) {
        fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    }
    if (fk_->JntToCart(q, out) < 0)
        return false;
    return true;
}

bool QpIkSolver::fk_deg(const KDL::JntArray& q_deg,
                        KDL::Frame& out)
{
    KDL::JntArray q_rad(q_deg.rows());
    for (unsigned int i = 0; i < q_deg.rows(); ++i)
        q_rad(i) = q_deg(i) * M_PI / 180.0;

    return fk_rad(q_rad, out);
}


void QpIkSolver::computeError(const KDL::Frame& cur,
                              const KDL::Frame& target,
                              Eigen::VectorXd& err) {
    err.resize(6);

    err(0) = target.p.x() - cur.p.x();
    err(1) = target.p.y() - cur.p.y();
    err(2) = target.p.z() - cur.p.z();

    KDL::Rotation R_err = target.M * cur.M.Inverse();
    KDL::Vector r = R_err.GetRot();
    err(3) = r[0];
    err(4) = r[1];
    err(5) = r[2];

    double a = err.tail<3>().norm();
    if (a > max_angle_) {
        err.tail<3>() *= max_angle_ / a;
    }
}

double QpIkSolver::evaluateError(const KDL::JntArray& q,
                                 const KDL::Frame& target) {
    KDL::Frame cur;
    if (fk_->JntToCart(q, cur) < 0)
        return std::numeric_limits<double>::infinity();

    Eigen::VectorXd err;
    computeError(cur, target, err);
    return err.head<3>().norm() + err.tail<3>().norm();
}

KDL::JntArray QpIkSolver::generateRandomNearby(const KDL::JntArray& q,
                                               double radius) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(-radius, radius);

    KDL::JntArray out = q;
    for (unsigned i = 0; i < q.rows(); ++i) {
        out(i) += dis(gen);
        if (has_joint_limits_)
            out(i) = std::clamp(out(i), min_q_(i), max_q_(i));
    }
    return out;
}

bool QpIkSolver::solve(const KDL::JntArray& q_init,
                       const KDL::Frame& target,
                       KDL::JntArray& q_out) {

    std::vector<KDL::JntArray> seeds = {
        q_init,
        home_config_,
        generateRandomNearby(q_init, 0.5)
    };

    double best_err = std::numeric_limits<double>::infinity();
    KDL::JntArray best_q = q_init;

    for (const auto& seed : seeds) {
        KDL::JntArray q_tmp;
        double err;

        bool ok = false;
        if (method_ == SolveMethod::OSQP)
            ok = solveFromSeedOSQP(seed, target, q_tmp, err);
        else if (method_ == SolveMethod::QP_PGD)
            ok = solveFromSeedPGD(seed, target, q_tmp, err);
        else if (method_ == SolveMethod::SERVO_IK)
            ok = solveFromSeedServoIK(seed, target, q_tmp, err);
        else
            throw std::runtime_error("Unknown IK solve method.");

        if (ok) {
            q_out = q_tmp;
            return true;
        }

        if (err < best_err) {
            best_err = err;
            best_q = q_tmp;
        }
    }

    q_out = best_q;
    return false;
}

// ----------------- Manipulability ------------------
double QpIkSolver::computeManipulability(const KDL::JntArray& q)
{
    int n = chain_.getNrOfJoints();

    KDL::Jacobian jac_kdl(n);
    if (jac_->JntToJac(q, jac_kdl) < 0)
        return 0.0;

    const Eigen::MatrixXd& J = jac_kdl.data;

    // JJ^T ∈ R^{6×6}
    Eigen::MatrixXd JJt = J * J.transpose();

    // 数值稳定性：加一个很小的正则
    JJt += 1e-12 * Eigen::MatrixXd::Identity(6, 6);

    double det = JJt.determinant();
    if (det <= 0.0 || !std::isfinite(det))
        return 0.0;

    return std::sqrt(det);
}

Eigen::VectorXd QpIkSolver::computeManipulabilityGradient(
        const KDL::JntArray& q,
        double eps)
{
    int n = chain_.getNrOfJoints();
    Eigen::VectorXd grad(n);
    grad.setZero();

    KDL::JntArray q_plus = q;
    KDL::JntArray q_minus = q;

    for (int i = 0; i < n; ++i)
    {
        q_plus(i)  += eps;
        q_minus(i) -= eps;

        double w_plus  = computeManipulability(q_plus);
        double w_minus = computeManipulability(q_minus);

        grad(i) = (w_plus - w_minus) / (2.0 * eps);

        // restore
        q_plus(i)  = q(i);
        q_minus(i) = q(i);
    }

    return grad;
}





/* ============================================================
 *  OSQP SOLVER 
 * ============================================================ */
bool QpIkSolver::solveFromSeedOSQP(const KDL::JntArray& q_seed,
                               const KDL::Frame& target,
                               KDL::JntArray& q_out,
                               double& best_err) {
    int n = static_cast<int>(chain_.getNrOfJoints());
    if (n <= 0) { q_out = q_seed; best_err = std::numeric_limits<double>::infinity(); return false; }

    KDL::JntArray q = q_seed;
    KDL::JntArray best_q = q_seed;
    best_err = std::numeric_limits<double>::infinity();

    Eigen::VectorXd err(6);
    KDL::Frame cur;
    KDL::Jacobian jac_kdl(n);
    Eigen::MatrixXd J(n, n);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd;

    // OSQP 初始化一次
    OsqpEigen::Solver solver;
    Eigen::SparseMatrix<double> A(n, n); A.setIdentity();
    Eigen::SparseMatrix<double> H(n,n);
    Eigen::VectorXd g(n), lower(n), upper(n);
    solver.data()->setNumberOfVariables(n);
    solver.data()->setNumberOfConstraints(n);
    solver.data()->setLinearConstraintsMatrix(A);
    solver.settings()->setWarmStart(true);
    solver.settings()->setVerbosity(false);

    std::random_device rd; std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(-0.1, 0.1);
    int stagnation_count = 0;
    double last_total_err = 1e9;

    for (int iter = 0; iter < max_iter_; ++iter) {
        if (fk_->JntToCart(q, cur) < 0) break;
        computeError(cur, target, err);
        if (!err.allFinite()) break;

        if (jac_->JntToJac(q, jac_kdl) < 0) break;
        J = jac_kdl.data; if (!J.allFinite()) break;

        double pos_err = err.head<3>().norm();
        double rot_err = err.tail<3>().norm();
        double total_err = pos_err + rot_err;

        if (total_err < best_err) { best_err = total_err; best_q = q; }
        if (pos_err < pos_tol_ && rot_err < rot_tol_) { q_out = q; return true; }

        // Adaptive rotation weight
        double adaptive_w_rot = w_rot_ * (1.0 - std::min(pos_err / 0.1, 1.0));
        W_.setZero();
        W_.diagonal() << w_pos_, w_pos_, w_pos_, adaptive_w_rot, adaptive_w_rot, adaptive_w_rot;

        svd.compute(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
        double min_sv = svd.singularValues().minCoeff();
        double damping = std::max(w_reg_base_, 5e-4 * (1.0 - std::exp(-min_sv / 0.01)));

        // Nullspace + joint limit
        Eigen::VectorXd dq_ref(n); dq_ref.setZero();
        for (int i=0;i<n;++i) dq_ref(i) = -k_nullspace_*(q(i)-q_seed(i));

        Eigen::VectorXd limit_grad(n); limit_grad.setZero();
        if (has_joint_limits_) {
            for (int i=0;i<n;++i){
                double low = q(i)-min_q_(i), high = max_q_(i)-q(i);
                if (low<0.1) limit_grad(i)+=w_limit_*(0.1-low)/0.1;
                if (high<0.1) limit_grad(i)-=w_limit_*(0.1-high)/0.1;
            }
        }

        // Hessian & gradient
        Eigen::MatrixXd H_dense = J.transpose()*W_*J + damping*Eigen::MatrixXd::Identity(n,n);
        H_dense = (H_dense+H_dense.transpose())*0.5;
        H = H_dense.sparseView();
        g = -J.transpose()*W_*err - w_ns_*dq_ref - limit_grad;

        lower.setConstant(-dq_limit_); upper.setConstant(dq_limit_);

        if (iter==0) {
            solver.data()->setHessianMatrix(H);
            solver.data()->setGradient(g);
            solver.data()->setLowerBound(lower);
            solver.data()->setUpperBound(upper);
            if (!solver.initSolver()) break;
        } else {
            solver.updateHessianMatrix(H);
            solver.updateGradient(g);
            solver.updateBounds(lower, upper);
        }

        if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) break;

        Eigen::VectorXd dq = solver.getSolution();
        for (int i=0;i<n;++i) { q(i)+=dq(i); if (has_joint_limits_) q(i)=std::clamp(q(i), min_q_(i), max_q_(i)); }

        // Stagnation + random perturbation
        if (total_err > last_total_err*0.995) stagnation_count++; else stagnation_count=0;
        last_total_err = total_err;
        if (stagnation_count>8){
            for (int i=0;i<n;++i){ q(i)+=dis(gen)*0.1; if(has_joint_limits_) q(i)=std::clamp(q(i), min_q_(i), max_q_(i)); }
            stagnation_count=0; last_total_err=1e9;
        }
    }

    q_out = best_q;
    return false;
}

// bool QpIkSolver::solveFromSeedOSQP(
//         const KDL::JntArray& q_seed,
//         const KDL::Frame& target,
//         KDL::JntArray& q_out,
//         double& best_err)
// {
//     int n = static_cast<int>(chain_.getNrOfJoints());
//     if (n <= 0) {
//         q_out = q_seed;
//         best_err = std::numeric_limits<double>::infinity();
//         return false;
//     }
//     double pos_tol = pos_tol_;
//     double rot_tol = rot_tol_;

//     KDL::JntArray q = q_seed;
//     KDL::JntArray best_q = q_seed;
//     best_err = std::numeric_limits<double>::infinity();

//     Eigen::VectorXd err(6);
//     KDL::Frame cur;
//     KDL::Jacobian jac_kdl(n);
//     Eigen::MatrixXd J(n, n);
//     Eigen::JacobiSVD<Eigen::MatrixXd> svd;

//     // OSQP 初始化一次
//     OsqpEigen::Solver solver;
//     Eigen::SparseMatrix<double> A(n, n); A.setIdentity();
//     Eigen::SparseMatrix<double> H(n, n);
//     Eigen::VectorXd g(n), lower(n), upper(n);

//     solver.data()->setNumberOfVariables(n);
//     solver.data()->setNumberOfConstraints(n);
//     solver.data()->setLinearConstraintsMatrix(A);
//     solver.settings()->setWarmStart(true);
//     solver.settings()->setVerbosity(false);

//     for (int iter = 0; iter < max_iter_; ++iter) {
//         // 1) forward kinematics
//         if (fk_->JntToCart(q, cur) < 0) break;
//         computeError(cur, target, err);
//         if (!err.allFinite()) break;

//         // 2) jacobian
//         if (jac_->JntToJac(q, jac_kdl) < 0) break;
//         J = jac_kdl.data;
//         if (!J.allFinite()) break;

//         // 3) error norms
//         double pos_err = err.head<3>().norm();
//         double rot_err = err.tail<3>().norm();
//         double total_err = pos_err + rot_err;

//         if (total_err < best_err) {
//             best_err = total_err;
//             best_q = q;
//         }



//         // 5) adaptive rotation weight
//         double adaptive_w_rot = w_rot_ * (1.0 - std::min(pos_err / 0.1, 1.0));
//         W_.setZero();
//         W_.diagonal() << w_pos_, w_pos_, w_pos_,
//                          adaptive_w_rot, adaptive_w_rot, adaptive_w_rot;

//         // 6) damping (singularity robustness)
//         svd.compute(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
//         double min_sv = svd.singularValues().minCoeff();
//         double damping = std::max(w_reg_base_, 1e-3 * (1.0 - std::exp(-min_sv / 0.01)));


//         // ============ 奇异点诊断打印（新增） ============
//         if (min_sv < singularity_warn_thresh_) {

//             // 计算条件数（需要注意 sigma_min 可能为0）
//             double sigma_max = svd.singularValues().maxCoeff();
//             double cond = (min_sv > 1e-12) ? (sigma_max / min_sv) : 1e12;

//             // 在奇异点附近放宽误差要求
//             pos_tol = pos_tol_ * 20.0;
//             rot_tol = rot_tol_ * 10.0;  
//             // std::cout << "[IK WARNING] near singularity @ iter=" << iter
//             //         << " min_sv=" << min_sv
//             //         << " cond=" << cond
//             //         << " damping=" << damping
//             //         << " pos_err=" << pos_err
//             //         << " rot_err=" << rot_err
//             //         << " total_err=" << total_err
//             //         << std::endl;
//         }

//         // 4) convergence check
//         if (pos_err < pos_tol && rot_err < rot_tol) {
//             q_out = q;
//             return true;
//         }

//         // 7) nullspace reference (avoid large deviation from seed)
//         Eigen::VectorXd dq_ref(n); dq_ref.setZero();
//         for (int i = 0; i < n; ++i) {
//             dq_ref(i) = -k_nullspace_ * (q(i) - q_seed(i));
//         }

//         // 8) joint limit soft gradient
//         Eigen::VectorXd limit_grad(n); limit_grad.setZero();
//         if (has_joint_limits_) {
//             for (int i = 0; i < n; ++i) {
//                 double low = q(i) - min_q_(i);
//                 double high = max_q_(i) - q(i);
//                 if (low < 0.1)  limit_grad(i) += w_limit_ * (0.1 - low) / 0.1;
//                 if (high < 0.1) limit_grad(i) -= w_limit_ * (0.1 - high) / 0.1;
//             }
//         }

//         // 9) manipulability gradient (explicit, deterministic)
//         Eigen::VectorXd grad_manip(n);
//         if (use_manipulability_) {
//             grad_manip = computeManipulabilityGradient(q, eps_manip_);
//         } else {
//             grad_manip.setZero();
//         }

//         // 10) Hessian & gradient
//         Eigen::MatrixXd H_dense = J.transpose() * W_ * J
//                                   + damping * Eigen::MatrixXd::Identity(n, n);
//         H_dense = (H_dense + H_dense.transpose()) * 0.5;

//         H = H_dense.sparseView();
//         g = -J.transpose() * W_ * err
//             - w_ns_ * dq_ref
//             - limit_grad
//             - w_manip_ * grad_manip;  // maximize manipulability

//         lower.setConstant(-dq_limit_);
//         upper.setConstant(dq_limit_);

//         // 11) OSQP solve
//         if (iter == 0) {
//             solver.data()->setHessianMatrix(H);
//             solver.data()->setGradient(g);
//             solver.data()->setLowerBound(lower);
//             solver.data()->setUpperBound(upper);
//             if (!solver.initSolver()) break;
//         } else {
//             solver.updateHessianMatrix(H);
//             solver.updateGradient(g);
//             solver.updateBounds(lower, upper);
//         }

//         if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) break;

//         // 12) apply dq
//         Eigen::VectorXd dq = solver.getSolution();

//         // -----------------  打印/终止-退出 -------------------
//         double dq_norm = dq.norm();
//         if (dq_norm < 2e-5) {
//             break;
//         }
//         // if (min_sv < singularity_warn_thresh_ || dq_norm < 1e-6) {
//         //     std::cout << "... dq_norm=" << dq_norm << std::endl;
//         // }


//         for (int i = 0; i < n; ++i) {
//             q(i) += dq(i);
//             if (has_joint_limits_) {
//                 q(i) = std::clamp(q(i), min_q_(i), max_q_(i));
//             }
//         }
//     }

//     // 13) no convergence
//     q_out = best_q;
//     return false;
// }



/* ============================================================
 *  QP-PGD SOLVER
 * ============================================================ */
bool QpIkSolver::solveFromSeedPGD(const KDL::JntArray& q_seed,
                                 const KDL::Frame& target,
                                 KDL::JntArray& q_out,
                                 double& best_err)
{
    const int n = chain_.getNrOfJoints();
    KDL::JntArray q = q_seed;
    KDL::Frame cur;

    best_err = std::numeric_limits<double>::infinity();

    KDL::Jacobian jac_kdl(n);
    Eigen::VectorXd err(6);

    /* ================= PGD parameters ================= */
    const int    pgd_iters = 8;          // 内层 PGD 次数（建议 6~10）
    const double alpha0    = 0.3;        // 初始步长
    const double grad_eps  = 1e-6;       // 梯度 early-stop
    const double lambda_min = 1e-5;      // 最小阻尼
    const double lambda_max = 5e-4;      // 最大阻尼

    for (int iter = 0; iter < max_iter_; ++iter) {

        /* ---------- FK & error ---------- */
        fk_->JntToCart(q, cur);
        computeError(cur, target, err);

        const double pos_err = err.head<3>().norm();
        const double rot_err = err.tail<3>().norm();
        const double e = pos_err + rot_err;

        if (e < best_err) {
            best_err = e;
            q_out = q;
        }

        if (pos_err < pos_tol_ && rot_err < rot_tol_)
            return true;

        /* ---------- Jacobian ---------- */
        jac_->JntToJac(q, jac_kdl);
        const Eigen::MatrixXd& J = jac_kdl.data;

        /* ---------- adaptive damping ---------- */
        double lambda = w_reg_base_;
        lambda = std::clamp(lambda, lambda_min, lambda_max);

        /* ======================================================
         *  Local QP:
         *    min ||J dq - err||_W^2 + λ ||dq||^2
         * ====================================================== */

        Eigen::MatrixXd H =
            J.transpose() * W_ * J
            + lambda * Eigen::MatrixXd::Identity(n, n);

        Eigen::VectorXd g = J.transpose() * W_ * err;

        Eigen::VectorXd dq = Eigen::VectorXd::Zero(n);

        /* ================= PGD loop ================= */
        for (int k = 0; k < pgd_iters; ++k) {

            const double step = alpha0 / (1.0 + k);

            // ∇f = H dq - g
            Eigen::VectorXd grad = H * dq - g;

            if (grad.norm() < grad_eps)
                break;

            dq.noalias() -= step * grad;

            // box constraint on dq
            for (int i = 0; i < n; ++i) {
                dq(i) = std::clamp(dq(i), -dq_limit_, dq_limit_);
            }
        }

        /* ---------- apply dq ---------- */
        for (int i = 0; i < n; ++i) {
            q(i) += dq(i);
            if (has_joint_limits_) {
                q(i) = std::clamp(q(i), min_q_(i), max_q_(i));
            }
        }
    }

    return false;
}


// bool QpIkSolver::solveFromSeedServoIK(
//     const KDL::JntArray& q_seed,
//     const KDL::Frame& target,
//     KDL::JntArray& q_out,
//     double& best_err)
// {
//     const int dof = chain_.getNrOfJoints();
//     q_out = q_seed;

//     // --------------- 参数 ---------------
//     const double dt = 0.3;             // 放大步长
//     const int max_iter = 50;
//     const double pos_tol = pos_tol_;
//     const double rot_tol = rot_tol_;

//     // 增益上限
//     const double Kp_max = 15.0;
//     const double Kr_max = 2.0;

//     // DLS 阻尼
//     const double lambda = 1e-4;

//     KDL::ChainFkSolverPos_recursive fk(chain_);
//     KDL::ChainJntToJacSolver jac(chain_);

//     best_err = 1e9;

//     for (int iter = 0; iter < max_iter; ++iter)
//     {
//         // 1. FK
//         KDL::Frame ee;
//         fk.JntToCart(q_out, ee);

//         // 2. 误差
//         KDL::Vector dp = target.p - ee.p;
//         KDL::Rotation R_err = target.M * ee.M.Inverse();
//         KDL::Vector rot_err = R_err.GetRot();

//         double pos_err = dp.Norm();
//         double ori_err = rot_err.Norm();
//         double err = pos_err + ori_err;

//         best_err = std::min(best_err, err);
//         if (pos_err < pos_tol && ori_err < rot_tol)
//             return true;

//         // 3. 自适应增益（误差越大增益越大）
//         double Kp = std::min(Kp_max, pos_err * 300.0 + 0.5);
//         double Kr = std::min(Kr_max, ori_err * 30.0 + 0.5);

//         // 4. 期望末端速度
//         Eigen::VectorXd xdot(6);
//         xdot.segment<3>(0) = Kp * Eigen::Vector3d(dp.x(), dp.y(), dp.z());
//         xdot.segment<3>(3) = Kr * Eigen::Vector3d(rot_err.x(), rot_err.y(), rot_err.z());

//         // 5. Jacobian
//         KDL::Jacobian J(dof);
//         jac.JntToJac(q_out, J);
//         Eigen::MatrixXd Je = J.data;

//         // 6. DLS 伪逆
//         Eigen::MatrixXd JJt = Je * Je.transpose();
//         JJt += lambda * Eigen::MatrixXd::Identity(6, 6);
//         Eigen::VectorXd qdot = Je.transpose() * JJt.inverse() * xdot;

//         // 7. dq 限幅（关键）
//         Eigen::VectorXd dq = qdot * dt;
//         for (int i = 0; i < dof; ++i)
//             dq(i) = std::clamp(dq(i), -dq_limit_, dq_limit_);

//         // 8. 更新关节
//         for (int i = 0; i < dof; ++i)
//         {
//             q_out(i) += dq(i);
//             if (has_joint_limits_) {
//                 q_out(i) = std::clamp(q_out(i), min_q_(i), max_q_(i));
//             }
//         }
//     }

//     return false;
// }

bool QpIkSolver::solveFromSeedServoIK(
    const KDL::JntArray& q_seed,
    const KDL::Frame& target,
    KDL::JntArray& q_out,
    double& best_err)
{
    const int n = chain_.getNrOfJoints();
    q_out = q_seed;

    const int max_iter = max_iter_;
    const double pos_tol = pos_tol_;
    const double rot_tol = rot_tol_;

    const double w_pos = w_pos_;
    const double w_rot = w_rot_;

    const double lambda = 1e-4;
    const double Kp_max = 5.0;
    const double Kr_max = 5.0;
    const double step_scale = 0.6;
    const double w_ns = w_ns_;
    const double k_null = k_nullspace_;

    KDL::ChainFkSolverPos_recursive fk(chain_);
    KDL::ChainJntToJacSolver jac(chain_);

    best_err = 1e9;

    // OSQP 初始化一次（只 init 一次）
    OsqpEigen::Solver solver;
    solver.settings()->setVerbosity(false);
    solver.settings()->setWarmStart(true);

    Eigen::SparseMatrix<double> A(n, n);
    A.setIdentity();
    A.makeCompressed();

    solver.data()->setNumberOfVariables(n);
    solver.data()->setNumberOfConstraints(n);
    solver.data()->setLinearConstraintsMatrix(A);

    bool initialized = false;

    for (int iter = 0; iter < max_iter; ++iter)
    {
        // 1. FK
        KDL::Frame ee;
        fk.JntToCart(q_out, ee);

        // 2. 误差
        KDL::Vector dp = target.p - ee.p;
        KDL::Rotation R_err = target.M * ee.M.Inverse();
        KDL::Vector rot_err = R_err.GetRot();

        double pos_err = dp.Norm();
        double ori_err = rot_err.Norm();
        double err = pos_err + ori_err;

        best_err = std::min(best_err, err);
        if (pos_err < pos_tol && ori_err < rot_tol)
            return true;

        // 3. 自适应增益
        double Kp = std::min(Kp_max, pos_err * 10.0 + 0.5);
        double Kr = std::min(Kr_max, ori_err * 10.0 + 0.5);

        // 4. 期望末端速度
        Eigen::VectorXd xdot(6);
        xdot.segment<3>(0) = Kp * Eigen::Vector3d(dp.x(), dp.y(), dp.z());
        xdot.segment<3>(3) = Kr * Eigen::Vector3d(rot_err.x(), rot_err.y(), rot_err.z());

        // 5. Jacobian
        KDL::Jacobian J(n);
        jac.JntToJac(q_out, J);
        Eigen::MatrixXd Je = J.data;

        // 6. 权重矩阵 W
        Eigen::MatrixXd W = Eigen::MatrixXd::Identity(6, 6);
        W.diagonal() << w_pos, w_pos, w_pos, w_rot, w_rot, w_rot;

        // 7. 零空间项
        Eigen::VectorXd dq_ref(n);
        for (int i = 0; i < n; ++i)
            dq_ref(i) = -k_null * (q_out(i) - q_seed(i));

        // 8. QP Hessian & gradient
        Eigen::MatrixXd H_dense = Je.transpose() * W * Je;
        H_dense += (lambda + w_ns) * Eigen::MatrixXd::Identity(n, n);
        Eigen::VectorXd g = -Je.transpose() * W * xdot - w_ns * dq_ref;

        H_dense = (H_dense + H_dense.transpose()) * 0.5;

        // 9. 转成压缩稀疏矩阵
        Eigen::SparseMatrix<double> H(n, n);
        H = H_dense.sparseView();
        H.makeCompressed();

        // 10. bounds
        Eigen::VectorXd lb(n), ub(n);
        for (int i = 0; i < n; ++i)
        {
            lb(i) = -dq_limit_;
            ub(i) = dq_limit_;
        }

        // 11. 初始化 / 更新 OSQP
        if (!initialized)
        {
            solver.data()->setHessianMatrix(H);
            solver.data()->setGradient(g);
            solver.data()->setLowerBound(lb);
            solver.data()->setUpperBound(ub);

            if (!solver.initSolver()) {
                std::cout << "OSQP init failed!" << std::endl;
                return false;
            }
            initialized = true;
        }
        else
        {
            solver.updateHessianMatrix(H);
            solver.updateGradient(g);
            solver.updateBounds(lb, ub);
        }

        // 12. 求解
        if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
        {
            std::cout << "OSQP solve failed!" << std::endl;
            return false;
        }

        Eigen::VectorXd dq = solver.getSolution();
        // dq *= step_scale;

        // 13. 更新关节
        for (int i = 0; i < n; ++i)
        {
            q_out(i) += dq(i);
            if (has_joint_limits_)
            {
                q_out(i) = std::clamp(q_out(i), min_q_(i), max_q_(i));
            }
        }
    }

    return false;
}
