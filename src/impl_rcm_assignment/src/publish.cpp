// Functionality related to publishing ROS2 messages.

// Import the node header.
#include "node.hpp"

// Import the ROS interface.
#include "rclcpp/rclcpp.hpp"

// Imoport RCM kinematics.
#include "rcm/rcm_kinematics.hpp"

// include package headers.
#include "messages.hpp" // TODO


void RCM::Node::PublishState() {
    PublishJointVelocities();
    if (initialized_) {
        PublishTrocarMarker();
        PublishEta();
    }
}

void RCM::Node::PublishEta() {
    EtaMessage msg;
    msg.data = q_[7];
    eta_publisher_->publish(msg);
}

void RCM::Node::PublishTrocarMarker() {
    auto stamp = now();

    auto make_sphere = [&](int id, const Eigen::Vector3d & pos,
                           float r, float g, float b) {
        MarkerMsg m;
        m.header.frame_id = marker_frame_id_;
        m.header.stamp    = stamp.operator builtin_interfaces::msg::Time();
        m.ns              = "trocar";
        m.id              = id;
        m.type            = MarkerMsg::SPHERE;
        m.action          = MarkerMsg::ADD;
        m.pose.position.x = pos[0];
        m.pose.position.y = pos[1];
        m.pose.position.z = pos[2];
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = m.scale.z = 0.025;
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.85;
        return m;
    };

    // Green sphere: target trocar position (stays fixed if RCM works).
    marker_publisher_->publish(make_sphere(0, p_rcm_init_, 0.0f, 1.0f, 0.0f));
    // Red sphere: current trocar position (overlaps green when constraint holds).
    marker_publisher_->publish(make_sphere(1, p_rcm_,      1.0f, 0.0f, 0.0f));
}

void RCM::Node::PublishJointVelocities() {
    if (!joint_state_received_ || !velocity_received_) return;

    static constexpr double dt = 1.0 / 1000.0;
    auto dq = ComputeJointVelocities(dt);

    JointVelocityCommand msg;
    msg.data.assign(dq.data(), dq.data() + 7);
    joint_velocity_publisher_->publish(msg);
}