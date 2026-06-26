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
        // q_[7] is already set to the default eta in on_activate.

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

    /* Joint limit avoidance objective (gradient of manipulability w.r.t. q). */
    const Matrix<double, 8, 1> qmax = (Matrix<double, 8, 1>() <<
        Q_MAX_1_2_3_4 + Q_MAX_OFFSET_1_4,
        Q_MAX_1_2_3_4 + Q_MAX_OFFSET_2_3,
        Q_MAX_1_2_3_4 + Q_MAX_OFFSET_2_3,
        Q_MAX_1_2_3_4 + Q_MAX_OFFSET_1_4,
        Q_MAX_5_7     + Q_MAX_OFFSET_5_6_7,
        Q_MAX_6       + Q_MAX_OFFSET_5_6_7,
        Q_MAX_5_7     + Q_MAX_OFFSET_5_6_7,
        tool_params_.tool_length).finished();

    const Matrix<double, 8, 1> qmin = (Matrix<double, 8, 1>() <<
        Q_MIN_1_2_3_4 + Q_MIN_OFFSET_1_4,
        Q_MIN_1_2_3_4 + Q_MIN_OFFSET_2_3,
        Q_MIN_1_2_3_4 + Q_MIN_OFFSET_2_3,
        Q_MIN_1_2_3_4 + Q_MIN_OFFSET_1_4,
        Q_MIN_5_7     + Q_MIN_OFFSET_5_6_7,
        Q_MIN_6       + Q_MIN_OFFSET_5_6_7,
        Q_MIN_5_7     + Q_MIN_OFFSET_5_6_7,
        0.0).finished();

    Matrix<double, 8, 1> w_func;
    for (int i = 0; i < 8; i++) {
        double range = qmax[i] - qmin[i];
        w_func[i] = (-1.0 / 16.0) * std::pow((q_[i] - range / 2.0) / range, 2);
    }
    // On the first call w_func_old_ is zero-initialised but w_func is always
    // negative, so dwdq = w_func/dt would be a ~1000× spike that trips the
    // robot reflex.  Suppress it by seeding w_func_old_ on the first tick.
    if (w_func_old_.isZero()) w_func_old_ = w_func;
    Matrix<double, 8, 1> dwdq = (w_func - w_func_old_) / dt;
    w_func_old_ = w_func;

    /* Nullspace projections. */
    const Matrix3d             eye3 = Matrix3d::Identity();
    const Matrix<double, 8, 8> eye8 = Matrix<double, 8, 8>::Identity();

    Matrix<double, 8, 3> J_rcm_plus      = J_rcm.transpose() * (J_rcm * J_rcm.transpose()).inverse();
    Matrix<double, 8, 8> Null_Proj_1     = eye8 - J_rcm_plus * J_rcm;
    Matrix<double, 3, 8> J_tip_proj     = J_tip * Null_Proj_1;
    Matrix<double, 8, 3> J_tip_proj_plus = J_tip_proj.transpose() * (J_tip_proj * J_tip_proj.transpose()).inverse();
    Matrix<double, 8, 8> Null_Proj_2     = Null_Proj_1 * (eye8 - J_tip_proj_plus * J_tip_proj);


    /* RCM multi-priority control law. */
    Matrix<double, 8, 1> dq =
        J_rcm_plus * (k_rcm_ * eye3 * error_rcm) +
        J_tip_proj_plus * ((v_tip_ref + k_tip_ * eye3 * error_tip) -
                             J_tip * J_rcm_plus * (k_rcm_ * eye3 * error_rcm)) +
        Null_Proj_2 * dwdq;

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
