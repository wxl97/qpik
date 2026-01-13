// qp_ik_solver.cpp
#include "qp_ik_solver.h"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <random>
#include <limits>
#include <Eigen/SVD>
#include <OsqpEigen/OsqpEigen.h>

QpIkSolver::QpIkSolver(const KDL::Chain& chain,
                       const KDL::JntArray& home_config,
                       double max_reach)
    : chain_(chain), home_config_(home_config), max_reach_(max_reach) {
    int n = static_cast<int>(chain_.getNrOfJoints());
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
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
    int n = static_cast<int>(min_q.rows());
    min_q_.resize(n);
    max_q_.resize(n);
    for (int i = 0; i < n; ++i) {
        min_q_(i) = min_q(i);
        max_q_(i) = max_q(i);
    }
    has_joint_limits_ = true;
}

bool QpIkSolver::isTargetReachable(const KDL::Frame& target) const {
    // 简单球面可达性估计
    double dist = std::sqrt(target.p.x()*target.p.x() +
                            target.p.y()*target.p.y() +
                            target.p.z()*target.p.z());
    return dist <= max_reach_ * 0.95;
}

void QpIkSolver::computeError(const KDL::Frame& cur,
                              const KDL::Frame& target,
                              Eigen::VectorXd& err) {
    err.resize(6);
    // 位置误差
    err[0] = target.p.x() - cur.p.x();
    err[1] = target.p.y() - cur.p.y();
    err[2] = target.p.z() - cur.p.z();

    // 姿态误差
    KDL::Rotation R_err = target.M * cur.M.Inverse();
    KDL::Vector kdl_vec = R_err.GetRot();
    err[3] = kdl_vec[0];
    err[4] = kdl_vec[1];
    err[5] = kdl_vec[2];

    double norm = err.tail<3>().norm();
    if (norm > max_angle_) {
        err.tail<3>() *= max_angle_ / norm;
    }
}

KDL::JntArray QpIkSolver::generateRandomNearby(const KDL::JntArray& q,
                                               double radius) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(-radius, radius);

    KDL::JntArray q_rand = q;
    int n = static_cast<int>(q.rows());
    for (int i = 0; i < n; ++i) {
        q_rand(i) += dis(gen);
        if (has_joint_limits_) q_rand(i) = std::clamp(q_rand(i), min_q_(i), max_q_(i));
    }
    return q_rand;
}

double QpIkSolver::evaluateError(const KDL::JntArray& q,
                                 const KDL::Frame& target) {
    KDL::Frame cur;
    if (fk_->JntToCart(q, cur) < 0) return std::numeric_limits<double>::infinity();
    Eigen::VectorXd err(6);
    computeError(cur, target, err);
    if (!err.allFinite()) return std::numeric_limits<double>::infinity();
    return err.head<3>().norm() + err.tail<3>().norm();
}

bool QpIkSolver::solve(const KDL::JntArray& q_init,
                       const KDL::Frame& target,
                       KDL::JntArray& q_out) {
    if (!isTargetReachable(target)) {
        if (verbose_) std::cerr << "[WARN] Target may be unreachable\n";
    }

    std::vector<KDL::JntArray> seeds = {q_init, home_config_,
                                        generateRandomNearby(q_init, 0.5)};

    KDL::JntArray best_q = q_init;
    double best_err = std::numeric_limits<double>::infinity();

    for (const auto& seed : seeds) {
        KDL::JntArray q_temp;
        double local_err;
        if (solveFromSeed(seed, target, q_temp, local_err)) {
            q_out = q_temp;
            return true;
        }
        if (local_err < best_err) {
            best_err = local_err;
            best_q = q_temp;
        }
    }

    q_out = best_q;
    return false;
}

bool QpIkSolver::solveFromSeed(const KDL::JntArray& q_seed,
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
        double damping = std::max(w_reg_base_, 1e-3 * (1.0 - std::exp(-min_sv / 0.01)));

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
