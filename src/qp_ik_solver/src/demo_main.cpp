#include <iostream>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <string>
#include "arm_devices/ik_solver/ik_solver.h"
#include <kdl/chainfksolverpos_recursive.hpp>
#include <chrono>

// Compare target pose and FK result from IK solution
void printPoseComparison(const KDL::Frame& target,
                         const KDL::JntArray& q_sol,
                         const RmKdlIKSolver& solver,
                         const std::string& name = "Result")
{
    // 1) Compute forward kinematics from q_sol
    KDL::Frame fk_pose;
    solver.getFkSolver()->JntToCart(q_sol, fk_pose);

    // 2) Print target position
    std::cout << "=== " << name << " Pose Comparison ===\n";
    std::cout << "Target pos: "
              << target.p.x() << ", " << target.p.y() << ", " << target.p.z() << "\n";

    // 3) Print FK position
    std::cout << "FK pos    : "
              << fk_pose.p.x() << ", " << fk_pose.p.y() << ", " << fk_pose.p.z() << "\n";

    // 4) Position error (Euclidean norm)
    KDL::Vector pos_err = target.p - fk_pose.p;
    std::cout << "Pos error : " << pos_err.Norm() << " m\n";

    // 5) Print target and FK quaternion
    double qx, qy, qz, qw;
    target.M.GetQuaternion(qx, qy, qz, qw);
    std::cout << "Target quat: " << qx << ", " << qy << ", " << qz << ", " << qw << "\n";

    fk_pose.M.GetQuaternion(qx, qy, qz, qw);
    std::cout << "FK quat    : " << qx << ", " << qy << ", " << qz << ", " << qw << "\n";

    // 6) Orientation error: use GetRotAngle(axis, eps)
    KDL::Rotation R_err = target.M * fk_pose.M.Inverse();
    KDL::Vector axis;
    double rot_err_angle = R_err.GetRotAngle(axis); // returns angle, sets axis
    std::cout << "Rot error : " << rot_err_angle << " rad\n";
    std::cout << "=============================\n";
}

// Solve IK with timing and print pose comparison
bool solveWithTimingAndCompare(const KDL::JntArray& q_init,
                               const KDL::Frame& target,
                               RmKdlIKSolver& solver,
                               KDL::JntArray& q_out,
                               const std::string& name = "Result")
{
    using clock = std::chrono::high_resolution_clock;

    auto t_start = clock::now();
    bool ok = solver.solve(q_init, target, q_out);
    auto t_end = clock::now();

    std::chrono::duration<double, std::milli> ms = t_end - t_start;

    if (ok) {
        std::cout << "[IK] Success in " << ms.count() << " ms\n";
    } else {
        std::cout << "[IK] Not fully converged (time: " << ms.count() << " ms)\n";
    }

    // Print joint results
    for (unsigned int i = 0; i < q_out.rows(); ++i) {
        std::cout << name << " q[" << i << "] = " << q_out(i) << "\n";
    }

    // Compare target vs FK(q_out)
    printPoseComparison(target, q_out, solver, name);
    return ok;
}


int main(int argc, char** argv)
{
    try {
        using clock = std::chrono::high_resolution_clock;
        auto total_start = clock::now();

        // 1. URDF 路径 —— 用实际路径替换
        std::string pkg_share = ament_index_cpp::get_package_share_directory("rm_description");
        std::string urdf_path = pkg_share + "/urdf/rm_75.urdf";

        // 2. 指定 base_link 和 tip_link 名字（要和 URDF 里保持一致）
        std::string base_link = "base_link";
        std::string tip_link  = "Link7";

        // 3. 创建 IK 求解器实例
        RmKdlIKSolver solver(urdf_path, base_link, tip_link, 0.01, 0.01);
        solver.setMaxIterations(100);
        solver.setTolerance(1e-3, 1e-3);

        // 4. 设置一个初始关节角（这里简单设为 0）
        KDL::JntArray q_init(7);
        q_init(0) = 0.0;  q_init(1) = 0.8; q_init(2) = 0.0; 
        q_init(3) = 1.2; q_init(4) = 0.0; q_init(5) = 1.0; q_init(6) = 3.0;

                // ==== Test Case 1: Original target 1 ====
        KDL::Vector pos1(0.3, 0.15, 0.35);
        KDL::Rotation rot1 = KDL::Rotation::Quaternion(-0.913820, 0.405822, 0.001015, 0.015495);
        KDL::Frame target1(rot1, pos1);

        KDL::JntArray q_sol1;
        solveWithTimingAndCompare(q_init, target1, solver, q_sol1, "Target1");

        // ==== Test Case 2: Original target 2 ====
        KDL::Vector pos2(-0.3, -0.2, 0.3);
        KDL::Rotation rot2 = KDL::Rotation::Quaternion(0.929434, -0.368768, -0.009886, 0.008024);
        KDL::Frame target2(rot2, pos2);

        KDL::JntArray q_sol2;
        solveWithTimingAndCompare(q_sol1, target2, solver, q_sol2, "Target2");

        // ==== ADDITIONAL TEST CASES ====
        
        // Test Case 3: High position (reach upward)
        KDL::Vector pos3(0.0, 0.0, 0.5);
        KDL::Rotation rot3 = KDL::Rotation::Quaternion(0.707107, 0.0, 0.707107, 0.0); // Z-up orientation
        KDL::Frame target3(rot3, pos3);
        
        KDL::JntArray q_sol3;
        solveWithTimingAndCompare(q_sol2, target3, solver, q_sol3, "Target3_High");

        // Test Case 4: Far right position
        KDL::Vector pos4(0.4, 0.3, 0.2);
        KDL::Rotation rot4 = KDL::Rotation::Quaternion(0.5, 0.5, 0.5, 0.5); // Arbitrary orientation
        KDL::Frame target4(rot4, pos4);
        
        KDL::JntArray q_sol4;
        solveWithTimingAndCompare(q_sol3, target4, solver, q_sol4, "Target4_FarRight");

        // Test Case 5: Near singular configuration (straight arm)
        KDL::Vector pos5(0.1, 0.0, 0.45);
        KDL::Rotation rot5 = KDL::Rotation::Quaternion(1.0, 0.0, 0.0, 0.0); // Identity rotation
        KDL::Frame target5(rot5, pos5);
        
        KDL::JntArray q_sol5;
        solveWithTimingAndCompare(q_sol4, target5, solver, q_sol5, "Target5_NearSingular");

        // Test Case 6: Low position near base
        KDL::Vector pos6(0.0, 0.0, 0.1);
        KDL::Rotation rot6 = KDL::Rotation::Quaternion(0.0, 0.0, 0.0, 1.0); // Identity
        KDL::Frame target6(rot6, pos6);
        
        KDL::JntArray q_sol6;
        solveWithTimingAndCompare(q_sol5, target6, solver, q_sol6, "Target6_Low");

        // Test Case 7: Complex orientation
        KDL::Vector pos7(0.2, -0.2, 0.3);
        KDL::Rotation rot7 = KDL::Rotation::RPY(0.5, 0.3, 0.8); // Roll, Pitch, Yaw
        KDL::Frame target7(rot7, pos7);
        
        KDL::JntArray q_sol7;
        solveWithTimingAndCompare(q_sol6, target7, solver, q_sol7, "Target7_ComplexOrientation");

        // Test Case 8: Return to original position for consistency check
        KDL::JntArray q_sol8;
        solveWithTimingAndCompare(q_sol7, target1, solver, q_sol8, "Target8_ReturnToStart");

        // Complete Duration
        auto total_end = clock::now();
        std::chrono::duration<double, std::milli> total_ms = total_end - total_start;
        std::chrono::duration<double> total_seconds = total_end - total_start;

        std::cout << "\n=== TOTAL TIME STATISTICS ===\n";
        std::cout << "Total execution time: " << total_ms.count() << " ms\n";
        std::cout << "Total execution time: " << total_seconds.count() << " seconds\n";
        std::cout << "Number of test cases: 8\n";
        std::cout << "Average time per test: " << total_ms.count() / 8.0 << " ms\n";
        std::cout << "=============================\n";


        // // 5. 构造一个目标末端位姿
        // //    平移到 (0.4, 0.0, 0.3)，姿态用单位四元数
        // KDL::Vector pos1(0.3, 0.15, 0.35);
        // KDL::Rotation rot1 = KDL::Rotation::Quaternion(-0.913820, 0.405822, 0.001015, 0.015495);
        // KDL::Frame target1(rot1, pos1);


        // // 6. 调用 IK 求解
        // KDL::JntArray q_sol1;
        // bool success1 = solver.solve(q_init, target1, q_sol1);

        // // 7. 打印结果
        // if (success1) {
        //     std::cout << "IK solve success!\n";
        // } else {
        //     std::cout << "IK did not fully converge, but here is the result:\n";
        // }
        // for (unsigned int i = 0; i < q_sol1.rows(); ++i) {
        //     std::cout << "q1[" << i << "] = " << q_sol1(i) << std::endl;
        // }

        // // First target
        // solveWithTimingAndCompare(q_init, target1, solver, q_sol1, "Target1");


        // // 5. 构造一个目标末端位姿
        // //    平移到 (0.4, 0.0, 0.3)，姿态用单位四元数
        // KDL::Vector pos2(-0.3, -0.2, 0.3);
        // KDL::Rotation rot2 = KDL::Rotation::Quaternion( 0.929434, -0.368768, -0.009886, 0.008024);
        // KDL::Frame target2(rot2, pos2);

        // // 6. 调用 IK 求解
        // KDL::JntArray q_sol2;
        // bool success2 = solver.solve(q_sol1, target2, q_sol2);

        // // 7. 打印结果
        // if (success2) {
        //     std::cout << "IK solve success!\n";
        // } else {
        //     std::cout << "IK did not fully converge, but here is the result:\n";
        // }
        // for (unsigned int i = 0; i < q_sol2.rows(); ++i) {
        //     std::cout << "q2[" << i << "] = " << q_sol2(i) << std::endl;
        // }

        // // Second target (use q_sol1 as next initial guess)
        // solveWithTimingAndCompare(q_sol1, target2, solver, q_sol2, "Target2");

    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
