"""Launch file reference: every feature you may need, in one place.

Run:   ros2 launch ./launch_reference.launch.py               (a launch file can be run by path)
       ros2 launch ./launch_reference.launch.py ns:=robot1 use_fake_camera:=false
       ros2 launch ./launch_reference.launch.py --show-args    (lists the arguments)

Inside a package, put it in launch/ and install it from setup.py (data_files)
or CMakeLists.txt (install(DIRECTORY launch ...)), then: ros2 launch <pkg> <file>.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ns = LaunchConfiguration("ns")
    use_fake = LaunchConfiguration("use_fake_camera")
    rate = LaunchConfiguration("rate_hz")

    # Path to a file installed by a package (works after colcon build + source).
    params_file = PathJoinSubstitution([FindPackageShare("bootcamp_pipeline"), "config", "params.yaml"])

    return LaunchDescription([
        # 1. Arguments: ros2 launch ... name:=value
        DeclareLaunchArgument("ns", default_value="", description="namespace for all nodes"),
        DeclareLaunchArgument("use_fake_camera", default_value="true"),
        DeclareLaunchArgument("rate_hz", default_value="10.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="true with Gazebo or bag --clock"),
        LogInfo(msg=["launching with namespace '", ns, "'"]),

        # 2. Include another launch file, passing arguments.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("bootcamp_pipeline"), "launch", "camera_tf.launch.py"])),
            launch_arguments={"cam_z": "0.6"}.items(),
        ),

        # 3. Group: namespace + several nodes. Topics without a leading / get the namespace.
        GroupAction([
            PushRosNamespace(ns),
            Node(
                package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
                # params: a YAML file and inline values (later ones win)
                parameters=[params_file, {"rate_hz": rate, "use_sim_time": LaunchConfiguration("use_sim_time")}],
                condition=IfCondition(use_fake),             # only if use_fake_camera is true
                output="screen",
            ),
            Node(
                package="bootcamp_pipeline", executable="detector", name="detector",
                parameters=[params_file],
                # remap (topic in the code, topic it really reads). Change the second one,
                # e.g. ("/camera/image_raw", "/camera/color/image_raw") for a RealSense.
                remappings=[("/camera/image_raw", "/camera/image_raw")],
                arguments=["--ros-args", "--log-level", "info"],
                respawn=True, respawn_delay=2.0,             # restart it if it crashes
                output="screen",
            ),
        ]),

        # 4. Conditions with expressions.
        LogInfo(msg="real camera mode: make sure the driver is running", condition=UnlessCondition(use_fake)),
        LogInfo(msg="high rate!", condition=IfCondition(PythonExpression([rate, " > 20.0"]))),

        # 5. Delay something (e.g. wait for a driver to come up).
        TimerAction(period=3.0, actions=[LogInfo(msg="3 s after start")]),

        # 6. Run any command (here: show the topics once everything is up).
        TimerAction(period=4.0, actions=[ExecuteProcess(cmd=["ros2", "topic", "list"], output="screen")]),
    ])

