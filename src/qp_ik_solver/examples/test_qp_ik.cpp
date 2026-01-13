#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/frames.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <iostream>
#include <vector>
#include <iomanip>
#include "qp_ik_solver.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

int main(int argc, char** argv)
{
    // --- 1. URDF 文件路径 ---
    std::string pkg_share = ament_index_cpp::get_package_share_directory("rm_description");
    std::string urdf_file = pkg_share + "/urdf/rm_75.urdf";

    // --- 2. base_link 和 tip_link ---
    std::string base_link = "base_link";
    std::string tip_link  = "Link7";

    // --- 3. 构建 KDL Tree & Chain ---
    KDL::Tree tree;
    if (!kdl_parser::treeFromFile(urdf_file, tree)) {
        std::cerr << "[ERROR] Failed to parse URDF: " << urdf_file << std::endl;
        return -1;
    }

    KDL::Chain chain;
    if (!tree.getChain(base_link, tip_link, chain)) {
        std::cerr << "[ERROR] Failed to get KDL chain from "
                  << base_link << " to " << tip_link << std::endl;
        return -1;
    }
    std::cout << "[INFO] Chain has " << chain.getNrOfJoints() << " joints." << std::endl;

    // --- 4. 创建 QP IK solver ---
    KDL::JntArray home_config(7);
    home_config.data.setZero(); // 或设为你想要的 home 位形
    double max_reach = 0.9; 

    QpIkSolver solver(chain,home_config, max_reach);
    solver.setVerbose(true);

    // --- 5. 初始化关节角 ---
    KDL::JntArray q_init(chain.getNrOfJoints());
    q_init(0) = -1.1096;
    q_init(1) = 1.1620;
    q_init(2) = -0.4650;
    q_init(3) = 1.0107;
    q_init(4) = -1.0606;
    q_init(5) = -1.5503;
    q_init(6) = 1.0735;

    // --- 6. 设置关节上下限 ---
    KDL::JntArray q_min(chain.getNrOfJoints()), q_max(chain.getNrOfJoints());
    for (unsigned i = 0; i < chain.getNrOfJoints(); ++i) {
        q_min(i) = -2.0 * M_PI;
        q_max(i) = 2.0 * M_PI;
    }
    solver.setJointLimits(q_min, q_max);

    // --- 7. 定义多个目标位姿 ---
    std::vector<KDL::Frame> targets;

    KDL::Frame t1;
    t1.p = KDL::Vector(0.25, -0.45, 0.188);
    t1.M = KDL::Rotation::Quaternion(0.0, 0.7071, 0.0, 0.7071); // 绕 Y 轴 90°
    targets.push_back(t1);

    KDL::Frame t2;
    t2.p = KDL::Vector(0.1, -0.2, 0.3);
    t2.M = KDL::Rotation::Quaternion(0.0, 0.0, 0.0, 1.0); // 绕 Z 轴 90°
    targets.push_back(t2);

    // --- 8. 循环求解 IK ---
    KDL::JntArray q_sol(chain.getNrOfJoints());
    KDL::ChainFkSolverPos_recursive fk_solver(chain); // 提前创建一次

    for (size_t idx = 0; idx < targets.size(); ++idx) {
        const auto& target = targets[idx];
        std::cout << "\n[INFO] Solving target " << idx + 1 << std::endl;

        bool success = solver.solve(q_init, target, q_sol);

        if (success) {
            std::cout << "[INFO] IK solved successfully!" << std::endl;
        } else {
            std::cout << "[WARN] IK failed to converge." << std::endl;
        }

        // 输出关节解
        std::cout << "Joint solution (rad): ";
        std::cout << std::fixed << std::setprecision(6);
        for (unsigned i = 0; i < q_sol.rows(); ++i)
            std::cout << q_sol(i) << " ";
        std::cout << std::endl;

        // === 正运动学 (FK) ===
        KDL::Frame ee_final;
        fk_solver.JntToCart(q_sol, ee_final);

        // === 打印完整 pose：位置 + 四元数 ===
        std::cout << "FK Result - Position (x, y, z): "
                  << ee_final.p.x() << ", "
                  << ee_final.p.y() << ", "
                  << ee_final.p.z() << " [m]" << std::endl;

        double qx, qy, qz, qw;
        ee_final.M.GetQuaternion(qx, qy, qz, qw);
        std::cout << "FK Result - Orientation (quaternion x, y, z, w): "
                  << qx << ", " << qy << ", " << qz << ", " << qw << std::endl;

        // === 误差计算（不调用 private 函数）===
        KDL::Vector pos_err = target.p - ee_final.p;
        double pos_error = pos_err.Norm();

        KDL::Rotation R_err = target.M * ee_final.M.Inverse();
        KDL::Vector rot_vec = R_err.GetRot();
        double rot_error = rot_vec.Norm();

        std::cout << "Position error: " << pos_error << " m" << std::endl;
        std::cout << "Rotation error: " << rot_error << " rad" << std::endl;

        q_init = q_sol; // 下次以当前解为初值
    }

    return 0;
}