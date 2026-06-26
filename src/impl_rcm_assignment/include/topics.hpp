// Topic names for the middle-endoscope standalone simulation.
// Derived from RCM/include/topics.hpp; velocity topic updated for the middle arm.

namespace RCM {

  template <typename MessageT>
  struct topic_data
  {
    char name;
    MessageT message;
  };

  // Joint velocity commands — matches the JointVelocityCommandController ~/commands
  // topic so the same topic works for both fake hardware (joint_state_integrator)
  // and real hardware (ros2_control controller).
  const char JOINT_VELOCITY_TOPIC[] = "/joint_velocity_command_controller/commands";

  // Insertion depth feedback.
  const char ETA_TOPIC[] = "/rcm/eta";

  // Velocity commands from the virtual force_dimension node (middle arm).
  const char END_EFFECTOR_VELOCITY_TOPIC[] = "/robot/middle/feedback/velocity";

  // Joint states from the joint_state_integrator (fake hardware).
  const char JOINT_STATES_TOPIC[] = "/franka/joint_states";

}
