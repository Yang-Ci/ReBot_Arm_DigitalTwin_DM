from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _controller_exited(event, context):
    if context.is_shutdown:
        return []
    if event.returncode:
        raise RuntimeError(f"DM controller exited with code {event.returncode}")
    return [Shutdown(reason="DM controller stopped")]


def generate_launch_description():
    bringup_share = FindPackageShare("rebotarm_bringup")
    arm_config = LaunchConfiguration("arm_config")
    gripper_config = LaunchConfiguration("gripper_config")
    channel = LaunchConfiguration("channel")
    joint_state_rate = LaunchConfiguration("joint_state_rate")
    safe_home_max_vel = LaunchConfiguration("safe_home_max_vel")
    gripper_assist_torque = LaunchConfiguration("gripper_assist_torque")
    gripper_assist_kd = LaunchConfiguration("gripper_assist_kd")
    gripper_assist_velocity_threshold = LaunchConfiguration("gripper_assist_velocity_threshold")
    gripper_assist_velocity_full = LaunchConfiguration("gripper_assist_velocity_full")
    gripper_assist_speed_limit = LaunchConfiguration("gripper_assist_speed_limit")
    gripper_assist_breakaway_fraction = LaunchConfiguration(
        "gripper_assist_breakaway_fraction"
    )
    cmd_arbitration = LaunchConfiguration("cmd_arbitration")
    arm_namespace = LaunchConfiguration("arm_namespace")
    use_rviz = LaunchConfiguration("use_rviz")
    frame_id = LaunchConfiguration("frame_id")
    ee_frame_id = LaunchConfiguration("ee_frame_id")

    urdf_file = PathJoinSubstitution(
        [FindPackageShare("rebotarm_description"), "DM", "urdf", "reBot_Arm_DM.urdf"]
    )
    rviz_urdf_compat = PathJoinSubstitution(
        [bringup_share, "launch", "rviz_urdf_compat.py"]
    )
    rviz_config = PathJoinSubstitution([bringup_share, "rviz", "rebotarm.rviz"])
    robot_description = ParameterValue(
        Command(["python3 ", rviz_urdf_compat, " ", urdf_file]), value_type=str
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_config",
                default_value=PathJoinSubstitution([bringup_share, "config", "arm.yaml"]),
            ),
            DeclareLaunchArgument(
                "gripper_config",
                default_value=PathJoinSubstitution([bringup_share, "config", "gripper.yaml"]),
            ),
            DeclareLaunchArgument("channel", default_value=""),
            DeclareLaunchArgument("joint_state_rate", default_value="100.0"),
            DeclareLaunchArgument("safe_home_max_vel", default_value="0.8"),
            DeclareLaunchArgument("gripper_assist_torque", default_value="0.04"),
            DeclareLaunchArgument("gripper_assist_kd", default_value="0.001"),
            DeclareLaunchArgument("gripper_assist_velocity_threshold", default_value="0.02"),
            DeclareLaunchArgument("gripper_assist_velocity_full", default_value="0.22"),
            DeclareLaunchArgument("gripper_assist_speed_limit", default_value="0.8"),
            DeclareLaunchArgument(
                "gripper_assist_breakaway_fraction",
                default_value="0.30",
            ),
            DeclareLaunchArgument("cmd_arbitration", default_value="reject"),
            DeclareLaunchArgument("arm_namespace", default_value="rebotarm"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("frame_id", default_value="base_link"),
            DeclareLaunchArgument("ee_frame_id", default_value="end_link"),
            Node(
                package="rebotarmcontroller",
                executable="reBotArmController",
                on_exit=_controller_exited,
                name="reBotArmController",
                output="screen",
                parameters=[
                    {
                        "arm_config": arm_config,
                        "gripper_config": gripper_config,
                        "channel": channel,
                        "joint_state_rate": joint_state_rate,
                        "safe_home_max_vel": safe_home_max_vel,
                        "gripper_assist_torque": gripper_assist_torque,
                        "gripper_assist_kd": gripper_assist_kd,
                        "gripper_assist_velocity_threshold": gripper_assist_velocity_threshold,
                        "gripper_assist_velocity_full": gripper_assist_velocity_full,
                        "gripper_assist_speed_limit": gripper_assist_speed_limit,
                        "gripper_assist_breakaway_fraction": (
                            gripper_assist_breakaway_fraction
                        ),
                        "cmd_arbitration": cmd_arbitration,
                        "arm_namespace": arm_namespace,
                        "frame_id": frame_id,
                        "ee_frame_id": ee_frame_id,
                    }
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
                remappings=[("/joint_states", ["/", arm_namespace, "/joint_states"])],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
            ),
        ]
    )
