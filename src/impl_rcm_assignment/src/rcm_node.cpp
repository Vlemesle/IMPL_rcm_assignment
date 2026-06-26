// Import the node header.
#include "node.hpp"

// Import the ROS interface
#include "rclcpp/rclcpp.hpp"

// Import the RCM kinematics
#include "rcm/rcm_kinematics.hpp"
#include <Eigen/Eigen>

// Import topic names and QoS settings.
#include "topics.hpp"
#include "qos.hpp"
#include "messages.hpp"

//select namespace
using RCM::Node;

// Constructor
Node::Node(bool configure=true, bool activate=true) : rclcpp::Node("rcm_node")
{
    //Initialize default values
    active_ = false;
    configured_ = false;

    // configure and activate the node
    configure=activate ? true : configure;
    if (configure) on_configure();
    if (activate) on_activate();
}

// Destructor
Node::~Node()
{
    if(active_)  on_deactivate();
    if(configured_)  on_cleanup();
}

// Configures the ROS node by creating publishers, subscriptions, and 
// initializing parameters.
void Node::on_configure(void) {
    declare_parameter("k_rcm",         1.0);
    declare_parameter("k_tip",         1.0);
    declare_parameter("eta_init",      0.3);
    declare_parameter("marker_frame_id", std::string("panda_link0"));
    // w_t_b: world-to-robot-base 4x4 transform, row-major, 16 elements.
    // Defaults to identity so the node works even without a value (robot frame = world frame).
    declare_parameter("w_t_b", std::vector<double>{
        1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1});
    declare_parameter("tool_length", RCMToolParams{}.tool_length);
    configured_ = true;
}

void Node::on_activate(void) {
    auto qos = DefaultQoS();

    // Create the joint velocity publisher.
    joint_velocity_publisher_ = create_publisher<JointVelocityCommand>(
        RCM::JOINT_VELOCITY_TOPIC, qos);

    // Create the trocar marker publisher.
    marker_publisher_ = create_publisher<MarkerMsg>("/rcm/trocar_marker", qos);

    // Create the eta (insertion depth) publisher.
    eta_publisher_ = create_publisher<EtaMessage>(RCM::ETA_TOPIC, qos);

    // Initialize control state.
    p_rcm_.setZero();
    q_.setZero();
    q_[7]   = get_parameter("eta_init").as_double();
    k_rcm_          = get_parameter("k_rcm").as_double();
    k_tip_          = get_parameter("k_tip").as_double();
    marker_frame_id_ = get_parameter("marker_frame_id").as_string();

    // Load w_t_b (row-major) and store as Eigen matrix.
    auto v = get_parameter("w_t_b").as_double_array();
    if (v.size() == 16) {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                w_t_b_(r, c) = v[r * 4 + c];
    }
    tool_params_.tool_length = get_parameter("tool_length").as_double();

    p_tip_ref_.setZero();
    p_rcm_init_.setZero();
    w_func_old_.setZero();
    dq_old_.setZero();
    initialized_ = false;

    // Create subscriptions.
    SubscribeVelocities();
    SubscribeJointStates();

    // Create the publish timer.
    // TODO: make publish rate a ROS2 parameter.
    auto period = std::chrono::milliseconds(1); // 1000 Hz
    auto callback = [this]() { this->PublishState(); };
    timer_ = create_wall_timer(period, callback);

    active_ = true;
}

void Node::on_deactivate(void) {
    timer_.reset();
    joint_velocity_publisher_.reset();
    marker_publisher_.reset();
    velocity_subscription_.reset();
    joint_state_subscription_.reset();
    active_ = false;
}

void Node::on_cleanup(void) {
    configured_ = false;
}


// Error handling callback de-activates and cleans up.
void Node::on_error(void) {
  if(active_) on_deactivate();
  if(configured_) on_cleanup();
}

int main(int argc, char *argv[])
{
  // initialize ROS
  rclcpp::init(argc, argv);

  // create the node
  auto node = std::make_shared<Node>();

  // spin the node
  rclcpp::spin(node);

  // shutdown ROS
  rclcpp::shutdown();
  return 0;
}