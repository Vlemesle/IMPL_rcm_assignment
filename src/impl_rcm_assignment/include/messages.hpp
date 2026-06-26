// ROS2 message definitions.

// Import message types.
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "example_interfaces/msg/int32.hpp"
#include "example_interfaces/msg/float64.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

// Declare namespace.
namespace RCM {
    
    // Joint States from Franka message definition
    typedef sensor_msgs::msg::JointState FrankaJointState;

    // Lambda end-effector velocity message definition
    typedef geometry_msgs::msg::Vector3 VelocityMessage;

    // Franka joint velocity command message definition
    typedef std_msgs::msg::Float64MultiArray JointVelocityCommand;

    // RCM insertion-depth (eta) feedback message definition
    typedef example_interfaces::msg::Float64 EtaMessage;

    // TODO - Define custom message types for the RCM node if necessary.

    typedef visualization_msgs::msg::Marker MarkerMsg;
}