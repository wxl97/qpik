#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/frames.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>

#include <iostream>
#include <vector>
#include <iomanip>
#include <chrono>

#include "qp_ik_solver.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

int main(int argc, char** argv)
{
    // =====================================================
    // 1. URDF 文件路径
    // =====================================================
    std::string pkg_share =
        ament_index_cpp::get_package_share_directory("rm_description");
    std::string urdf_file = pkg_share + "/urdf/rm_75.urdf";

    std::string base_link = "base_link";
    std::string tip_link  = "Link7";

    // =====================================================
    // 2. 构建 KDL Tree & Chain
    // =====================================================
    KDL::Tree tree;
    if (!kdl_parser::treeFromFile(urdf_file, tree)) {
        std::cerr << "[ERROR] Failed to parse URDF: "
                  << urdf_file << std::endl;
        return -1;
    }

    KDL::Chain chain;
    if (!tree.getChain(base_link, tip_link, chain)) {
        std::cerr << "[ERROR] Failed to get KDL chain from "
                  << base_link << " to " << tip_link << std::endl;
        return -1;
    }

    std::cout << "[INFO] Chain has "
              << chain.getNrOfJoints()
              << " joints." << std::endl;

    // =====================================================
    // 3. 创建 QP IK Solver
    // =====================================================
    KDL::JntArray home_config(chain.getNrOfJoints());
    home_config.data.setZero();

    double max_reach = 0.9;
    QpIkSolver solver(chain, home_config, max_reach);
    solver.setVerbose(true);

    // =====================================================
    // 4. 固定初始关节角（非常关键）
    // =====================================================
    KDL::JntArray q_init(chain.getNrOfJoints());
    q_init(0) =  1.5936;
    q_init(1) = -1.2465;
    q_init(2) = -0.4855;
    q_init(3) = -1.5987;
    q_init(4) = -1.5157;
    q_init(5) = -1.0791;
    q_init(6) =  0.2592;

    // =====================================================
    // 5. 设置关节上下限
    // =====================================================
    KDL::JntArray q_min(chain.getNrOfJoints());
    KDL::JntArray q_max(chain.getNrOfJoints());

    for (unsigned i = 0; i < chain.getNrOfJoints(); ++i) {
        q_min(i) = -2.0 * M_PI;
        q_max(i) =  2.0 * M_PI;
    }
    solver.setJointLimits(q_min, q_max);

    // =====================================================
    // 6. 单一目标（用于 Warm Start 测试）
    // =====================================================
    KDL::Frame target;
    target.p = KDL::Vector(0.2500, -0.3321, 0.1435);
    target.M = KDL::Rotation::Quaternion(0.0, 0.7071, 0.0, 0.7071);

    // =====================================================
    // 7. 重复求解参数
    // =====================================================
    int repeat_times = 10;
    KDL::JntArray q_sol(chain.getNrOfJoints());

    KDL::ChainFkSolverPos_recursive fk_solver(chain);

    std::cout << "\n==========================================" << std::endl;
    std::cout << "[TEST] Warm Start Verification" << std::endl;
    std::cout << "==========================================" << std::endl;

    // =====================================================
    // 8. 重复 solve（不更新 q_init）
    // =====================================================
    for (int k = 0; k < repeat_times; ++k) {
        std::cout << "\n[TEST] Solve attempt " << k + 1 << std::endl;

        auto start_time = std::chrono::high_resolution_clock::now();

        // ⚠️ 每次都传同一个 q_init
        bool success = solver.solve(q_init, target, q_sol);

        auto end_time = std::chrono::high_resolution_clock::now();
        double elapsed_ms =
            std::chrono::duration<double, std::milli>(
                end_time - start_time).count();

        std::cout << "[TIMING] "
                  << std::fixed << std::setprecision(3)
                  << elapsed_ms << " ms";

        if (success) {
            std::cout << " [SUCCESS]";
        } else {
            std::cout << " [FAILED]";
        }
        std::cout << std::endl;

        // =================================================
        // 9. FK & 误差（可选，用于 sanity check）
        // =================================================
        if (success) {
            KDL::Frame ee_final;
            fk_solver.JntToCart(q_sol, ee_final);

            KDL::Vector pos_err = target.p - ee_final.p;
            double pos_error = pos_err.Norm();

            KDL::Rotation R_err =
                target.M * ee_final.M.Inverse();
            double rot_error = R_err.GetRot().Norm();

            std::cout << "  Position error: "
                      << pos_error << " m" << std::endl;
            std::cout << "  Rotation error: "
                      << rot_error << " rad" << std::endl;
        }
    }

    std::cout << "\n==========================================" << std::endl;
    std::cout << "[DONE] Warm Start test finished" << std::endl;
    std::cout << "==========================================" << std::endl;

    return 0;
}
