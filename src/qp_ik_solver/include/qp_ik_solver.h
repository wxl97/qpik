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
    enum class SolveMethod {
        OSQP,      // OSQP
        QP_PGD,    // Projected Gradient Descent
        SERVO_IK   // Servo IK 
    };

    QpIkSolver(const KDL::Chain& chain,
               const KDL::JntArray& home_config,
               double max_reach = 1.0);

    void setJointLimits(const KDL::JntArray& min_q,
                        const KDL::JntArray& max_q);

    void setSolveMethod(SolveMethod method) { method_ = method; }

    bool solve(const KDL::JntArray& q_init,
               const KDL::Frame& target,
               KDL::JntArray& q_out);

    void setVerbose(bool verbose) { verbose_ = verbose; }

    double evaluateError(const KDL::JntArray& q,
                         const KDL::Frame& target);

    void computeError(const KDL::Frame& cur,
                      const KDL::Frame& target,
                      Eigen::VectorXd& err);

    bool fk_rad(const KDL::JntArray& q,
                KDL::Frame& out);

    bool fk_deg(const KDL::JntArray& q,
                KDL::Frame& out);
private:
    // ---------------- core solvers ----------------
    bool solveFromSeedOSQP(const KDL::JntArray& q_seed,
                           const KDL::Frame& target,
                           KDL::JntArray& q_out,
                           double& best_err);

    bool solveFromSeedPGD(const KDL::JntArray& q_seed,
                          const KDL::Frame& target,
                          KDL::JntArray& q_out,
                          double& best_err);

    bool solveFromSeedServoIK(const KDL::JntArray& q_seed,
                          const KDL::Frame& target,
                          KDL::JntArray& q_out,
                          double& best_err);

    // ---------------- helpers ----------------
    bool isTargetReachable(const KDL::Frame& target) const;
    KDL::JntArray generateRandomNearby(const KDL::JntArray& q,
                                       double radius);

    // manipulability
    double computeManipulability(const KDL::JntArray& q);

    // numerical gradient
    Eigen::VectorXd computeManipulabilityGradient(
        const KDL::JntArray& q,
        double eps = 1e-4);
    
    
private:
    // Robot model
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_;

    // Solver mode
    SolveMethod method_ = SolveMethod::OSQP;

    // Parameters
    int max_iter_ = 50;
    double pos_tol_ = 5e-4;
    double rot_tol_ = 5e-3;
    double dq_limit_ = 0.2;

    double w_pos_ = 15.0;
    double w_rot_ = 3.0;
    double w_reg_base_ = 1e-4;
    double w_ns_ = 0.01;
    double k_nullspace_ = 0.1;
    double w_limit_ = 100.0;

    double max_angle_ = M_PI / 4.0;
    bool verbose_ = false;

    // PGD specific
    double pgd_step_size_ = 0.2;

    // Joint limits
    bool has_joint_limits_ = false;
    Eigen::VectorXd min_q_, max_q_;

    // Workspace
    double max_reach_;

    // Home config
    KDL::JntArray home_config_;

    // Weight matrix
    Eigen::DiagonalMatrix<double, 6> W_;

    // ---------------- Manipulability ----------------
    // 是否启用 manipulability 优化
    bool use_manipulability_ = true;

    // manipulability 梯度的数值扰动步长
    double eps_manip_ = 2e-5;

    // manipulability 的权重
    double w_manip_ = 0.005;

    double singularity_warn_thresh_ = 0.01; // 奇异值阈值

};

#endif // ARM_DEVICES_QP_IK_SOLVER_H
