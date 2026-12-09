"""Static TFs of the camera: base_link -> camera_link -> camera_optical_frame.

camera_link follows the robot convention (x forward, y left, z up).
camera_optical_frame follows the image convention (z forward, x right, y down).
The fixed rotation between them is roll = -pi/2, yaw = -pi/2. Forgetting it is
the usual reason for poses that come out rotated 90 degrees.

    ros2 launch bootcamp_pipeline camera_tf.launch.py cam_x:=0.1 cam_z:=0.5 cam_pitch:=0.3
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {"cam_x": "0.1", "cam_y": "0.0", "cam_z": "0.5", "cam_roll": "0.0", "cam_pitch": "0.0", "cam_yaw": "0.0"}
    c = {k: LaunchConfiguration(k) for k in args}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description="camera pose in base_link (m, rad)") for k, v in args.items()]
        + [
            Node(package="tf2_ros", executable="static_transform_publisher", name="tf_base_to_camera",
                 arguments=["--x", c["cam_x"], "--y", c["cam_y"], "--z", c["cam_z"],
                            "--roll", c["cam_roll"], "--pitch", c["cam_pitch"], "--yaw", c["cam_yaw"],
                            "--frame-id", "base_link", "--child-frame-id", "camera_link"]),
            Node(package="tf2_ros", executable="static_transform_publisher", name="tf_camera_to_optical",
                 arguments=["--roll", "-1.5707963", "--yaw", "-1.5707963",
                            "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame"]),
        ]
    )
