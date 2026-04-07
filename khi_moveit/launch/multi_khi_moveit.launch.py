import os
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "use_rviz", default_value="false", description="Launch RViz"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="Use sim time"),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Robot description - multi-robot URDF (now includes ros2_control tags)
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([
            FindPackageShare("khi_description"), "urdf", "multi_rs007l.urdf.xacro"
        ]),
        " robot_name:=rs007l-b001 robot_series:=rs",
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # Semantic description - multi-robot SRDF (plain file, not xacro)
    srdf_path = os.path.join(
        get_package_share_directory("khi_description"), "srdf", "multi_rs007l.srdf")
    with open(srdf_path, "r") as f:
        srdf_content = f.read()
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(srdf_content, value_type=str)
    }

    # Kinematics
    kinematics_yaml_raw = load_yaml("khi_moveit", "config/multi_kinematics.yaml")
    kinematics_yaml = {"robot_description_kinematics": kinematics_yaml_raw}

    # Planning pipelines + OMPL config
    planning_pipelines = load_yaml("khi_moveit", "config/planning_pipelines.yaml")
    ompl_planning = load_yaml("khi_moveit", "config/multi_ompl_planning.yaml")
    planning_pipelines["ompl"].update(ompl_planning)

    # Trajectory execution
    trajectory_execution = load_yaml("khi_moveit", "config/trajectory_execution.yaml")

    # MoveIt controllers (tells MoveIt which FollowJointTrajectory action servers exist)
    moveit_simple_controllers_yaml = load_yaml("khi_moveit", "config/multi_controllers.yaml")
    controller_manager_path = "moveit_simple_controller_manager/MoveItSimpleControllerManager"
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,
        "moveit_controller_manager": controller_manager_path,
    }

    # Planning scene monitor
    planning_scene_monitor_parameters = load_yaml(
        "khi_moveit", "config/planning_scene_monitor_parameters.yaml")

    # Joint limits
    joint_limits_yaml = load_yaml(
        "khi_description", "config/rs/rs007l-b001/multi_joint_limits.yaml")
    cartesian_limits_yaml = load_yaml("khi_moveit", "config/cartesian_limits.yaml")
    robot_description_planning = {
        "robot_description_planning": {
            **joint_limits_yaml,
            **cartesian_limits_yaml,
        }
    }

    # Write complex configs to YAML param files to avoid !!python/tuple issues
    def dict_to_param_file(params_dict):
        content = {"/**": {"ros__parameters": params_dict}}
        f = tempfile.NamedTemporaryFile(
            mode='w', prefix='moveit_params_', suffix='.yaml', delete=False)
        yaml.dump(content, f, default_flow_style=False)
        f.close()
        return f.name

    planning_pipelines_file = dict_to_param_file(planning_pipelines)

    # --- ros2_control: controller_manager + trajectory controllers ---
    ros2_controllers_yaml = os.path.join(
        get_package_share_directory("khi_moveit"), "config", "multi_ros2_controllers.yaml")

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            ros2_controllers_yaml,
        ],
        output="screen",
    )

    # Spawners for each controller
    controller_names = [
        "joint_state_broadcaster",
        "a1_arm_controller",
        "a1_gripper_controller",
        "a2_arm_controller",
        "a2_gripper_controller",
        "a3_arm_controller",
        "a3_gripper_controller",
    ]
    controller_spawners = []
    for name in controller_names:
        controller_spawners.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[name, "--controller-manager", "/controller_manager"],
                output="screen",
            )
        )

    # Move group node
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            planning_pipelines_file,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            robot_description_planning,
            {"default_planning_pipeline": "ompl"},
            {"use_sim_time": use_sim_time},
            {"ompl.totg.resample_dt": 0.5},  # 500ms vs 100ms default → fewer waypoints
        ],
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time},
        ],
    )

    # RViz (optional)
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = os.path.join(
        get_package_share_directory("khi_moveit"), "rviz", "moveit.rviz")
    # Detect VNC display — prefer :7 (Xvnc) over :1
    rviz_display = os.environ.get("DISPLAY", ":7")
    if os.path.exists("/tmp/.X11-unix/X7"):
        rviz_display = ":7"

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            planning_pipelines_file,
            kinematics_yaml,
            robot_description_planning,
            {"default_planning_pipeline": "ompl"},
        ],
        additional_env={
            "DISPLAY": rviz_display,
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "XDG_RUNTIME_DIR": "/tmp/runtime-root",
        },
        condition=IfCondition(use_rviz),
    )

    # Joint state reorder relay (IsaacSim publishes interleaved order on
    # /joint_states_raw; this node reorders to URDF order on /joint_states)
    joint_state_reorder_node = Node(
        package="isaac_sim_bridge",
        executable="joint_state_reorder",
        output="screen",
    )

    # MoveIt planner server (provides /plan_goal service used by gym_test.py)
    planner_server_node = Node(
        package="isaac_sim_bridge",
        executable="moveit_planner_server",
        output="screen",
    )

    nodes = [
        ros2_control_node,
        *controller_spawners,
        run_move_group_node,
        robot_state_publisher,
        joint_state_reorder_node,
        planner_server_node,
        rviz_node,
    ]

    return nodes
