// include/arm_devices/ik_solver/ik_solver.h
#pragma once
#include <string>
#include <memory>

#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/frames.hpp>

// 只做前置声明，避免在.h 里拉入大头文件
namespace KDL {
  class ChainFkSolverPos_recursive;
  class ChainJntToJacSolver;
  class Jacobian; // 私有函数用到了 Jacobian
}


class RmKdlIKSolver {
public:
    /**
     * @brief Constructor: builds KDL chain from a URDF file.
     * @param urdf_file   Path to the robot's URDF file.
     * @param base_link   Name of the base link in the URDF (fixed frame for the chain).
     * @param tip_link    Name of the end-effector link in the URDF.
     * @param lambda      Damping factor for DLS (default 0.1).
     * @param alpha       Gain for null-space manipulability optimization (default 0.1).
     */
    RmKdlIKSolver(const std::string& urdf_file, 
                  const std::string& base_link, 
                  const std::string& tip_link, 
                  double lambda = 0.1, 
                  double alpha = 0.1);

    /**
     * @brief Solve the IK for a given target end-effector pose.
     * @param q_init   Initial joint angles (starting guess) [size 7 for Realman arm].
     * @param target   Desired end-effector pose (KDL Frame).
     * @param q_out    Output joint angles (result will be written here if success) [size 7].
     * @return True if a solution is found within tolerance, False if failed (e.g., max iterations exceeded).
     */

    ~RmKdlIKSolver();

    bool solve(const KDL::JntArray& q_init, const KDL::Frame& target, KDL::JntArray& q_out);

    /// Set maximum iterations for the solver (default 100).
    void setMaxIterations(int max_iter) { max_iterations_ = max_iter; }
    /// Set error tolerance for convergence (default 1e-4 for both position (m) and angle (rad)).
    void setTolerance(double pos_tol, double rot_tol) { pos_tol_ = pos_tol; rot_tol_ = rot_tol; }

    // FK solver for verification utilities
    KDL::ChainFkSolverPos_recursive* getFkSolver() const { return fk_solver_.get(); }

    // 禁止拷贝，允许移动
    RmKdlIKSolver(const RmKdlIKSolver&)            = delete;
    RmKdlIKSolver& operator=(const RmKdlIKSolver&) = delete;
    RmKdlIKSolver(RmKdlIKSolver&&)                 = default;
    RmKdlIKSolver& operator=(RmKdlIKSolver&&)      = default;

public:
    /// 方便外部代码获取关节数
    unsigned int dof() const { return chain_.getNrOfJoints(); }

    bool fk_deg(const KDL::JntArray& q_deg, KDL::Frame& out) const;

    bool fk_rad(const KDL::JntArray& q_rad, KDL::Frame& out) const; 

private:
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;

    double lambda_      {0.1};   // 阻尼
    double alpha_       {0.1};   // 零空间权重
    int    max_iterations_ {100};
    double pos_tol_     {1e-4};
    double rot_tol_     {1e-4};

  // --- SVD-DLS adaptive damping parameters (tunable) ---
  double sigma_thresh_ = 0.08;   // Start adding damping when the smallest singular value < this
  double lambda_max_   = 0.1;   // Maximum damping strength (i.e., lambda_max)
  // Add low-pass filter for lambda2
  const double lambda2_threshold = 0.005; 
  mutable double lambda2_ema_ = 0.0;  // buffer of last lambda2
  const double lambda_phi = 0.8;      // larger lambda_phi, faster response

  // Add EMA for phi_min
  mutable double sigma_min_ema_ = 0.0;  // buffer of last sigma_min_ema_, mutable allow update in const function
  double SVD_phi_sigma_ = 0.8;    
  const double sigma_thresh_ema = 0.1; 

  // (Optional) For logging/telemetry or future gain scaling (not used in this minimal patch)
  double cond_thresh_    = 120.0; // Condition number threshold to consider Jacobian "ill-conditioned"
  double low_gain_scale_ = 0.3;   // Suggested gain scale when ill-conditioned

  // --- Parameters for sigma_min gradient secondary task ---
  double eps_sigma_ = 1e-3;   // finite difference step for sigma_min (rad)
  double beta_sigma_ = 0.5;   // smoothing factor for gradient

  // Persistent cache for smoothed gradient
  mutable Eigen::VectorXd grad_sigma_cache_;
  mutable bool grad_sigma_valid_ = false;






  // Compute SVD-based damped pseudoinverse J_pinv and return sigma_min / condition number
  void computeSvdDlsPinv(const Eigen::MatrixXd& J,
                        Eigen::MatrixXd& J_pinv,
                        double& sigma_min,
                        double& cond) const;

  // Compute approximate gradient of sigma_min (smoothed), return Eigen vector
  Eigen::VectorXd computeSigmaMinGradient(const KDL::JntArray& q_current,
                                          const Eigen::MatrixXd& J_e,
                                          const Eigen::MatrixXd& J_pinv);

  

  // Helper to compute manipulability measure (Yoshikawa's) given a Jacobian.
  double computeManipulability(const KDL::Jacobian& jac) const;
  // Helper to compute gradient of manipulability w.r.t. joints (numeric differentiation).
  void computeManipulabilityGradient(const KDL::JntArray& q, const double current_w, KDL::JntArray& grad);
    
};


