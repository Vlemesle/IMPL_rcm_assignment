// Functionality related to receiving ROS2 messages.

#include <algorithm>

// Import node header.
#include "node.hpp"

// Import package headers.
#include "messages.hpp"
#include "topics.hpp"
#include "qos.hpp"

// Scope namespace elements:
using RCM::Node;

// Subscribe to the Lambda haptic device's end-effector velocity commands.
void Node::SubscribeVelocities() {
    auto callback = [this](const VelocityMessage::SharedPtr msg) {
        latest_velocity_ = *msg;
        velocity_received_ = true;
    };
    auto topic = std::string(RCM::END_EFFECTOR_VELOCITY_TOPIC);
    auto qos = RCM::DefaultQoS();
    velocity_subscription_ = create_subscription<VelocityMessage>(topic, qos, callback);
    RCLCPP_INFO(get_logger(), "Subscribed to %s", topic.c_str());
}

// Subscribe to the Franka robot's current joint states.
void Node::SubscribeJointStates() {
    auto callback = [this](const FrankaJointState::SharedPtr msg) {
        // Ignore messages that don't carry at least 7 joints — e.g. the
        // EndoWrist joint states (4 joints) published on the same topic.
        if (msg->position.size() < 7) return;

        // Reorder joints into canonical joint1..7 order by name lookup.
        // Build the expected names from the first name in the message to detect
        // the namespace prefix (e.g. "robot_left_joint1" → prefix "robot_left_").
        latest_joint_state_ = *msg;
        if (!msg->name.empty()) {
            // Extract prefix: everything before the last underscore+digit group.
            const std::string& first = msg->name[0];
            std::string prefix;
            auto pos = first.rfind("joint");
            if (pos != std::string::npos) prefix = first.substr(0, pos);

            for (int i = 0; i < 7; ++i) {
                std::string expected = prefix + "joint" + std::to_string(i + 1);
                auto it = std::find(msg->name.begin(), msg->name.end(), expected);
                if (it != msg->name.end()) {
                    std::size_t idx = std::distance(msg->name.begin(), it);
                    latest_joint_state_.position[i] = msg->position[idx];
                    latest_joint_state_.velocity[i] = msg->velocity[idx];
                }
            }
        }
        joint_state_received_ = true;
    };
    auto topic = std::string(RCM::JOINT_STATES_TOPIC);
    auto qos = RCM::DefaultQoS();
    joint_state_subscription_ = create_subscription<FrankaJointState>(
        topic, qos, callback);
    RCLCPP_INFO(get_logger(), "Subscribed to %s", topic.c_str());
}