// Interface between the Lambda haptic devices and Franka robots
// conversion of lambda messages to Franka joint values subject to the RCM constraint

// Import the ROS interface.
#include "rclcpp/rclcpp.hpp"

// Import Eigen.
#include <eigen3/Eigen/Dense>

// Import RCM tool geometry struct.
#include "rcm/rcm_kinematics.hpp"

// Import message types.
#include "messages.hpp"

// Import the parameter management message info.
#include "rcl_interfaces/msg/set_parameters_result.hpp"
//

// Create RCM namespace
namespace RCM
{
    // Forward declare the node class.
    class Node : public rclcpp::Node
    {
        public:
            // Constructor and destructor.
            Node(bool , bool );
            ~Node();

            // Lifecycle management methods.
            void on_configure(void);
            void on_activate(void);
            void on_error(void);
            void on_deactivate(void);
            void on_cleanup(void);

        private:
            // Timer callback: collects state and publishes commands.
            void PublishState(void);
            // Publishes desired robot joint velocities.
            void PublishJointVelocities(void);
            // Publishes trocar marker (target = green, current = red).
            void PublishTrocarMarker(void);
            // Publishes the current RCM insertion depth (eta).
            void PublishEta(void);
            // Computes joint velocities using the RCM multi-priority control law.
            Eigen::Matrix<double, 8, 1> ComputeJointVelocities(double dt);
            // Subscribes to the Lambda haptic device's end-effector velocity commands.
            void SubscribeVelocities(void);
            // Subscribes to the Franka robot's current joint states.
            void SubscribeJointStates(void);

        private:
            // State variables to track the node's lifecycle status.
            bool active_;
            bool configured_;
            rclcpp::Publisher<JointVelocityCommand>::SharedPtr joint_velocity_publisher_;
            rclcpp::Publisher<MarkerMsg>::SharedPtr marker_publisher_;
            rclcpp::Publisher<EtaMessage>::SharedPtr eta_publisher_;
            rclcpp::Subscription<VelocityMessage>::SharedPtr velocity_subscription_;
            rclcpp::Subscription<FrankaJointState>::SharedPtr joint_state_subscription_;
            rclcpp::TimerBase::SharedPtr timer_;
            OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;

            // Latest received messages.
            FrankaJointState latest_joint_state_;
            VelocityMessage latest_velocity_;
            bool joint_state_received_{false};
            bool velocity_received_{false};

            // Control state (persistent across cycles).
            Eigen::Matrix<double, 8, 1> q_;           // integrated joint angles; q_[7] = eta
            Eigen::Vector3d             p_tip_ref_;   // integrated EE reference position
            Eigen::Vector3d             p_rcm_init_;   // trocar position captured at first cycle
            Eigen::Vector3d             p_rcm_;        // current trocar position (updated each cycle)
            Eigen::Matrix<double, 8, 1> w_func_old_;   // previous joint-limit objective
            Eigen::Matrix<double, 8, 1> dq_old_;       // previous joint velocities (filter)
            bool                        initialized_;   // true after first control cycle

            // World-to-robot-base transform (used to compute FK in world frame).
            Eigen::Matrix4d w_t_b_{Eigen::Matrix4d::Identity()};

            // Tool geometry parameters (loaded from YAML, per-robot).
            RCMToolParams tool_params_;

            // Control gains.
            double k_rcm_;
            double k_tip_;

            // TF frame used for trocar marker visualization.
            std::string marker_frame_id_;
    };


}