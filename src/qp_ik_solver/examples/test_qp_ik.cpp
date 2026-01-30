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
    home_config.data.setZero();
    double max_reach = 0.9;

    QpIkSolver solver(chain, home_config, max_reach);
    solver.setVerbose(true);

    // --- 5. 初始化关节角 ---
    KDL::JntArray q_init(chain.getNrOfJoints());
    q_init(0) = -0.728011;
    q_init(1) = 1.06841;
    q_init(2) = 0.103403;
    q_init(3) = 1.57125;
    q_init(4) = -0.761456;
    q_init(5) = -1.13005;
    q_init(6) = 0.268891;

    // --- 6. 设置关节上下限 ---
    KDL::JntArray q_min(chain.getNrOfJoints()), q_max(chain.getNrOfJoints());
    for (unsigned i = 0; i < chain.getNrOfJoints(); ++i) {
        q_min(i) = -2.0 * M_PI;
        q_max(i) = 2.0 * M_PI;
    }
    solver.setJointLimits(q_min, q_max);
    solver.setSolveMethod(QpIkSolver::SolveMethod::OSQP); 
    // --- 7. 生成 200 个连续目标点（线性插值） ---
    std::vector<KDL::Frame> targets;
    targets.reserve(200);

    KDL::Frame t_start;
    t_start.p = KDL::Vector(0.4, -0.2, 0.18);
    // t_start.M = KDL::Rotation::Quaternion(0.5, 0.5, 0.5, 0.5);
    // t_start.M = KDL::Rotation::Quaternion(0.0, 0.7071, 0.0, 0.7071);
    t_start.M = KDL::Rotation::Quaternion(0.0, 0.0, 0.0, 1.0);

    KDL::Frame t_end;
    t_end.p = KDL::Vector(0.0, 0.0, 0.4);
    // t_end.p = KDL::Vector(0.2, -0.4, 0.18);
    t_end.M = KDL::Rotation::Quaternion(0.0, 0.7071, 0.0, 0.7071);
    // t_end.M = KDL::Rotation::Quaternion(0.0, 0.0, 0.0, 1.0);

    int num = 50;
    for (int i = 0; i < num; ++i) {
        double alpha = double(i) / (num - 1);
        KDL::Vector p = t_start.p * (1 - alpha) + t_end.p * alpha;

        double qx1, qy1, qz1, qw1;
        double qx2, qy2, qz2, qw2;
        t_start.M.GetQuaternion(qx1, qy1, qz1, qw1);
        t_end.M.GetQuaternion(qx2, qy2, qz2, qw2);

        double qx = qx1 * (1 - alpha) + qx2 * alpha;
        double qy = qy1 * (1 - alpha) + qy2 * alpha;
        double qz = qz1 * (1 - alpha) + qz2 * alpha;
        double qw = qw1 * (1 - alpha) + qw2 * alpha;

        KDL::Rotation M = KDL::Rotation::Quaternion(qx, qy, qz, qw);
        targets.push_back(KDL::Frame(M, p));
    }

    // --- 8. 循环求解 IK ---
    KDL::JntArray q_sol(chain.getNrOfJoints());
    KDL::ChainFkSolverPos_recursive fk_solver(chain);

    std::vector<double> solve_times;
    std::vector<bool> success_flags;
    std::vector<double> pos_errors;
    std::vector<double> rot_errors;

    double total_time = 0.0;

    for (size_t idx = 0; idx < targets.size(); ++idx) {
        const auto& target = targets[idx];

        auto start_time = std::chrono::high_resolution_clock::now();
        bool success = solver.solve(q_init, target, q_sol);
        // std::cout << "IK result:" << q_sol(0) << ", " << q_sol(1) << ", " << q_sol(2) << ", " 
        // << q_sol(3) << ", " << q_sol(4) << ", " << q_sol(5) << "," << q_sol(6) << std::endl;
        auto end_time = std::chrono::high_resolution_clock::now();

        double elapsed_ms =
            std::chrono::duration<double, std::milli>(end_time - start_time).count();

        solve_times.push_back(elapsed_ms);
        success_flags.push_back(success);
        total_time += elapsed_ms;

        // FK 计算误差
        KDL::Frame ee_final;
        fk_solver.JntToCart(q_sol, ee_final);

        KDL::Vector pos_err_vec = target.p - ee_final.p;
        double pos_error = pos_err_vec.Norm();

        KDL::Rotation R_err = target.M * ee_final.M.Inverse();
        KDL::Vector rot_vec = R_err.GetRot();
        double rot_error = rot_vec.Norm();

        pos_errors.push_back(pos_error);
        rot_errors.push_back(rot_error);

        std::cout << std::fixed << std::setprecision(6);
        std::cout << "[Point " << idx + 1 << "] "
                  << "time=" << elapsed_ms << " ms, "
                  << (success ? "SUCCESS" : "FAIL") << ", "
                  << "pos_err=" << pos_error << " m, "
                  << "rot_err=" << rot_error << " rad"
                  << std::endl;

        q_init = q_sol;  // 用当前解作为下一点初值
    }

    // --- 9. 统计信息 ---
    int success_count = 0;
    double min_time = 1e9, max_time = 0.0;
    double max_pos_err = 0.0, max_rot_err = 0.0;

    for (size_t i = 0; i < targets.size(); ++i) {
        if (success_flags[i]) success_count++;
        min_time = std::min(min_time, solve_times[i]);
        max_time = std::max(max_time, solve_times[i]);
        max_pos_err = std::max(max_pos_err, pos_errors[i]);
        max_rot_err = std::max(max_rot_err, rot_errors[i]);
    }

    std::cout << "\n" << std::string(60, '=') << std::endl;
    std::cout << "[SUMMARY] " << num << "-point Path IK Test" << std::endl;
    std::cout << "Success: " << success_count << " / " << targets.size() << std::endl;
    std::cout << "Total time: " << total_time << " ms" << std::endl;
    std::cout << "Average time: " << total_time / targets.size() << " ms" << std::endl;
    std::cout << "Min time: " << min_time << " ms, Max time: " << max_time << " ms" << std::endl;
    std::cout << "Max pos err: " << max_pos_err << " m" << std::endl;
    std::cout << "Max rot err: " << max_rot_err << " rad" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    return 0;
}
