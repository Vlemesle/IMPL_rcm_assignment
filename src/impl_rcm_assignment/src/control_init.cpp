#include "node.hpp"
#include "rcm/rcm_kinematics.hpp"

#include <cmath>
#include <algorithm>

using RCM::Node;
using namespace Eigen;

Eigen::Matrix<double, 8, 1> Node::ComputeJointVelocities(double dt) {

    /* On first call: initialise internal state from actual measurements. */
    if (!initialized_) {
        for (int i = 0; i < 7; i++) q_[i] = latest_joint_state_.position[i];

        std::array<double, 7> q_arr;
        for (int i = 0; i < 7; i++) q_arr[i] = q_[i];

        Matrix4d T_tip, T_rcm;
        Matrix<double, 3, 8> J_tip, J_rcm;
        RCMForwardKinematics(q_arr, q_[7], w_t_b_, tool_params_, T_tip, T_rcm, J_tip, J_rcm);

        p_rcm_init_ = T_rcm.block<3, 1>(0, 3);
        p_tip_ref_ = T_tip.block<3, 1>(0, 3);
        initialized_ = true;
    }

    /* Obtain positions and Jacobians from FK. */
    std::array<double, 7> q_meas;
    for (int i = 0; i < 7; i++) q_meas[i] = latest_joint_state_.position[i];

    Matrix4d T_tip, T_rcm;
    Matrix<double, 3, 8> J_tip, J_rcm;
    RCMForwardKinematics(q_meas, q_[7], w_t_b_, tool_params_, T_tip, T_rcm, J_tip, J_rcm);

    Vector3d p_rcm  = T_rcm.block<3, 1>(0, 3);
    Vector3d p_tip = T_tip.block<3, 1>(0, 3);
    p_rcm_ = p_rcm;

    /* Integrate reference trajectory. */
    Vector3d v_tip_ref(latest_velocity_.x, latest_velocity_.y, latest_velocity_.z);
    p_tip_ref_ += dt * v_tip_ref;

    /* Errors. */
    Vector3d error_tip = p_tip_ref_ - p_tip;
    Vector3d error_rcm  = p_rcm_init_ - p_rcm;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
        "p_rcm=[%.3f,%.3f,%.3f] err_rcm=%.4f  p_tip=[%.3f,%.3f,%.3f] err_tip=%.4f",
        p_rcm[0], p_rcm[1], p_rcm[2], error_rcm.norm(),
        p_tip[0], p_tip[1], p_tip[2], error_tip.norm());

    // -------------------------------------------------------------------------
    // Simple end-effector velocity tracking — no RCM constraint.
    //
    // The pseudoinverse J_tip† maps the desired Cartesian velocity to joint
    // velocities.  The trocar point (red sphere) is free to drift because no
    // task locks it in place.
    //
    // Observe: as the arm moves, err_rcm grows → the red sphere separates from
    // the green one.  Your goal is to replace this block with the multi-priority
    // control law that keeps err_rcm ≈ 0 while still tracking the end-effector.
    // -------------------------------------------------------------------------

    Matrix<double, 8, 3> J_tip_plus =
        J_tip.transpose() * (J_tip * J_tip.transpose()).inverse();

    // TODO: replace with the multi-priority RCM control law:
    //
    //   J_rcm_plus       = J_rcm† = J_rcmᵀ (J_rcm J_rcmᵀ)⁻¹
    //   Null_Proj_1      = I - J_rcm_plus J_rcm
    //   J_tip_proj      = J_tip Null_Proj_1
    //   J_tip_proj_plus = J_tip_proj†
    //   Null_Proj_2      = Null_Proj_1 (I - J_tip_proj_plus J_tip_proj)
    //
    //   dq = J_rcm_plus      * (k_rcm_ * error_rcm)
    //      + J_tip_proj_plus * ((v_tip_ref + k_tip_ * error_tip)
    //                            - J_tip * J_rcm_plus * (k_rcm_ * error_rcm))
    //      + Null_Proj_2      * dwdq    (joint-limit avoidance)

    Matrix<double, 8, 1> dq = J_tip_plus * (v_tip_ref + k_tip_ * error_tip);

    /* Integrate joint angles and update eta. */
    q_ += dq * dt;
    q_[7] = std::clamp(q_[7], 0.0, tool_params_.tool_length);

    /* Saturate and filter joint velocities (Franka joints only). */
    for (int i = 0; i < 7; i++) {
        dq[i] = 0.8 * dq_old_[i] + 0.2 * dq[i];
        dq[i] = std::min( 1.0 * dt + dq_old_[i],
                 std::max(-1.0 * dt + dq_old_[i], dq[i]));
        dq_old_[i] = dq[i];
    }

    return dq;
}
