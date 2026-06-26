#include <cmath>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3.hpp"

static constexpr double PUBLISH_RATE_HZ = 100.0;
static constexpr double DT = 1.0 / PUBLISH_RATE_HZ;

class TrajectoryGeneratorNode : public rclcpp::Node
{
public:
  TrajectoryGeneratorNode()
  : rclcpp::Node("trajectory_generator_node"), t_(0.0)
  {
    declare_parameter("mode",      std::string("circle"));
    declare_parameter("amplitude", 0.03);
    declare_parameter("frequency", 0.2);
    declare_parameter("plane",     std::string("yz"));

    pub_ = create_publisher<geometry_msgs::msg::Vector3>(
      "/robot/middle/feedback/velocity", 10);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / PUBLISH_RATE_HZ)),
      [this]() { publish(); });
  }

private:
  void publish()
  {
    const auto mode  = get_parameter("mode").as_string();
    const double amp = get_parameter("amplitude").as_double();
    const double fr  = get_parameter("frequency").as_double();
    const auto plane = get_parameter("plane").as_string();

    geometry_msgs::msg::Vector3 msg;

    if (mode == "circle") {
      const double c = amp * std::cos(2.0 * M_PI * fr * t_);
      const double s = amp * std::sin(2.0 * M_PI * fr * t_);
      if (plane == "xz")      { msg.x = c; msg.z = s; }
      else if (plane == "xy") { msg.x = c; msg.y = s; }
      else                    { msg.y = c; msg.z = s; }  // yz (default)
    } else if (mode == "sine") {
      const double v = amp * std::sin(2.0 * M_PI * fr * t_);
      if (plane == "xz" || plane == "xy") msg.x = v;
      else                                 msg.y = v;
    }
    // mode == "zero": all fields stay 0.0

    pub_->publish(msg);
    t_ += DT;
  }

  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double t_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryGeneratorNode>());
  rclcpp::shutdown();
  return 0;
}
