// qp_ik_solver.h
#ifndef ARM_DEVICES_QP_IK_SOLVER_H
#define ARM_DEVICES_QP_IK_SOLVER_H

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/frames.hpp>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <OsqpEigen/OsqpEigen.h>
#include <memory>

class QpIkSolver {
public:
    // 构造函数：必须传入 chain + home 配置 + 最大工作半径
    QpIkSolver(const KDL::Chain& chain,
               const KDL::JntArray& home_config,
               double max_reach = 1.0);

    // 设置关节限位（可选）
    void setJointLimits(const KDL::JntArray& min_q, const KDL::JntArray& max_q);

    // 主求解接口
    bool solve(const KDL::JntArray& q_init,
               const KDL::Frame& target,
               KDL::JntArray& q_out);

    void setVerbose(bool verbose) { verbose_ = verbose; } ;

    double evaluateError(const KDL::JntArray& q, const KDL::Frame& target);
    void computeError(const KDL::Frame& cur, const KDL::Frame& target, Eigen::VectorXd& err);

private:
    // 辅助函数
    bool solveFromSeed(const KDL::JntArray& q_seed,
                       const KDL::Frame& target,
                       KDL::JntArray& q_out,
                       double& best_err);
    bool isTargetReachable(const KDL::Frame& target) const;
    Eigen::Vector3d rotationMatrixToRotVec(const Eigen::Matrix3d& R) const;
    KDL::JntArray generateRandomNearby(const KDL::JntArray& q, double radius);

    // Robot model
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_;

    // Parameters
    int max_iter_ = 200;
    double pos_tol_ = 2e-4;       // 1 cm
    double rot_tol_ = 1e-3;       // ～2.86 deg
    double dq_limit_ = 0.1;       // rad per iteration
    double w_pos_ = 20.0;
    double w_rot_ = 5.0;
    double w_reg_base_ = 5e-4;
    double w_ns_ = 0.02;
    double k_nullspace_ = 0.02;
    double k_escape_ = 0.1;
    double w_limit_ = 100.0;
    double max_angle_ = M_PI / 4.0;  
    bool verbose_ = false;
    bool has_joint_limits_ = false;

    // Joint limits
    Eigen::VectorXd min_q_, max_q_;

    // Workspace
    double max_reach_;

    // Home config for multi-seed
    KDL::JntArray home_config_;

    // Weight matrix
    Eigen::DiagonalMatrix<double, 6, 6> W_;
};

#endif // ARM_DEVICES_QP_IK_SOLVER_H