"""
Standalone middle-endoscope simulation / real-hardware bringup.

Nodes started:
  1. trajectory_generator_node — synthetic velocity publisher on /robot/middle/feedback/velocity
  2. rcm_node                 — RCM constraint solver; publishes to
                                /joint_velocity_command_controller/commands + trocar marker
  3a. [fake]  joint_state_integrator — integrates commands → /franka/joint_states
  3b. [real]  ros2_control_node      — FrankaHardwareInterface
              spawner (joint_state_broadcaster)
              spawner (joint_velocity_command_controller)
  4. robot_state_publisher    — /franka/joint_states → /tf → RViz
  5. rviz2

Launch arguments:
  use_fake_hardware  true (default) | false — fake sim vs real robot
  robot_ip           IP of real Franka robot (only needed when use_fake_hardware:=false)
  mode               circle (default) | sine | zero
  amplitude          velocity amplitude m/s  (default 0.03)
  frequency          trajectory Hz           (default 0.2)
  plane              yz (default) | xz | xy
  k_rcm              RCM constraint gain     (default 5.0)
  k_tip             EE tracking gain        (default 5.0)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ── Launch arguments ──────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument('use_fake_hardware', default_value='false',
                              description='true = joint_state_integrator sim; false = real Franka'),
        DeclareLaunchArgument('robot_ip', default_value='172.16.0.10',
                              description='IP of the real Franka robot (use_fake_hardware:=false only)'),
        DeclareLaunchArgument('mode',      default_value='circle',
                              description='Velocity trajectory mode (circle|sine|zero)'),
        DeclareLaunchArgument('amplitude', default_value='0.03',
                              description='Velocity amplitude in m/s'),
        DeclareLaunchArgument('frequency', default_value='0.2',
                              description='Trajectory frequency in Hz'),
        DeclareLaunchArgument('plane',     default_value='xy',
                              description='Motion plane (yz|xz|xy)'),
        DeclareLaunchArgument('k_rcm',     default_value='5.0',
                              description='RCM constraint gain'),
        DeclareLaunchArgument('k_tip',    default_value='5.0',
                              description='End-effector tracking gain'),
    ]

    use_fake  = LaunchConfiguration('use_fake_hardware')
    robot_ip  = LaunchConfiguration('robot_ip')
    mode      = LaunchConfiguration('mode')
    amplitude = LaunchConfiguration('amplitude')
    frequency = LaunchConfiguration('frequency')
    plane     = LaunchConfiguration('plane')
    k_rcm     = LaunchConfiguration('k_rcm')
    k_tip    = LaunchConfiguration('k_tip')

    # ── URDF ─────────────────────────────────────────────────────────────────
    # arm_id=panda → joint names panda_joint1..7, base link panda_link0.
    # use_fake_hardware switches ros2_control between GenericSystem and
    # FrankaHardwareInterface (real hardware only; ignored in fake mode since
    # we bypass ros2_control with joint_state_integrator).
    franka_xacro = os.path.join(
        get_package_share_directory('impl_rcm_assignment'),
        'urdf', 'panda_with_tool.urdf.xacro')

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ', franka_xacro,
            ' use_fake_hardware:=', use_fake,
            ' fake_sensor_commands:=false',
            ' robot_ip:=', robot_ip,
        ]),
        value_type=str)

    # ── Config / RViz paths ───────────────────────────────────────────────────
    pkg_share        = get_package_share_directory('impl_rcm_assignment')
    tip_params = os.path.join(pkg_share, 'config', 'tip_tool_params.yaml')
    controllers_yaml = os.path.join(pkg_share, 'config', 'controllers.yaml')
    rviz_config      = os.path.join(pkg_share, 'rviz',   'middle_endoscope.rviz')

    # ── Shared nodes (fake + real) ────────────────────────────────────────────
    # Delay trajectory_generator_node so the velocity controller is fully active
    # before any non-zero command is sent.  Without the delay, rcm_node has been
    # publishing non-zero joint velocities for several seconds by the time
    # the ForwardCommandController activates, causing a velocity-discontinuity
    # reflex on the real robot (step from 0 to steady-state in one cycle).
    # 2 s covers fake hardware (no spawner delay needed).
    # 6 s covers real hardware (spawner at 3 s + 4 s, plus activation margin).
    trajectory_gen = TimerAction(period=6.0, actions=[Node(
        package='impl_rcm_assignment',
        executable='trajectory_generator_node',
        name='trajectory_generator_node',
        output='screen',
        parameters=[{
            'mode':      mode,
            'amplitude': amplitude,
            'frequency': frequency,
            'plane':     plane,
        }],
    )])

    rcm = Node(
        package='impl_rcm_assignment',
        executable='rcm_node',
        name='rcm_node',
        output='screen',
        parameters=[
            tip_params,
            {
                'k_rcm':           k_rcm,
                'k_tip':          k_tip,
                'eta_init':        0.3,
                'marker_frame_id': 'panda_link0',
            },
        ],
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        remappings=[('joint_states', '/franka/joint_states')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['--display-config', rviz_config],
        # VS Code snap injects GTK_PATH/GTK_EXE_PREFIX pointing to snap GTK modules
        # whose RPATHs pull in /snap/core20/.../libpthread.so.0 (glibc 2.31), which
        # is incompatible with system glibc 2.35 → fatal symbol error at startup.
        additional_env={'GTK_PATH': '', 'GTK_EXE_PREFIX': ''},
        output='screen',
    )

    # ── Fake hardware path ────────────────────────────────────────────────────
    # Integrates /joint_velocity_command_controller/commands → /franka/joint_states.
    # No ros2_control stack needed.
    integrator = Node(
        package='impl_rcm_assignment',
        executable='joint_state_integrator',
        name='joint_state_integrator',
        output='screen',
        condition=IfCondition(use_fake),
    )

    # ── Real hardware path ────────────────────────────────────────────────────
    # ros2_control_node loads FrankaHardwareInterface and exposes the controllers.
    # Controller types are declared in controllers.yaml under controller_manager,
    # and controller-specific params (joints, interface_name) are declared under
    # their own top-level namespace — required by ForwardCommandController.
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controllers_yaml,
        ],
        remappings=[('joint_states', '/franka/joint_states')],
        output='screen',
        condition=UnlessCondition(use_fake),
    )

    spawn_jsb = TimerAction(period=3.0, actions=[
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster'],
            output='screen',
            condition=UnlessCondition(use_fake),
        ),
    ])

    spawn_jvcc = TimerAction(period=4.0, actions=[
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_velocity_command_controller'],
            output='screen',
            condition=UnlessCondition(use_fake),
        ),
    ])

    return LaunchDescription([
        *args,
        trajectory_gen,
        rcm,
        rsp,
        rviz,
        # fake hardware
        integrator,
        # real hardware
        ros2_control_node,
        spawn_jsb,
        spawn_jvcc,
    ])
