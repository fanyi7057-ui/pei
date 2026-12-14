"""Menu 8: one patrol controller and the two li-5.39 depth support nodes."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, IncludeLaunchDescription
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = Path(__file__).resolve().parents[1]
    patrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package / "launch" / "patrol_test.launch.py")),
        launch_arguments={"steps": "true", "enable_motion": LaunchConfiguration("enable_motion"),
                          "start_base": LaunchConfiguration("start_base")}.items())
    depth = Node(package="wheel_robot", executable="astra_camera_node",
        name="astra_camera", namespace="camera", output="screen",
        parameters=[str(package / "config" / "astra_camera.yaml"),
                    {"enable_color": False, "enable_depth": True}])
    detector = Node(package="wheel_robot", executable="step_detector_node.py",
        name="step_detector", output="screen",
        parameters=[str(package / "config" / "step_approach_test.yaml"),
                    {"publish_debug_image": False, "enable_file_log": False}])
    return LaunchDescription([
        DeclareLaunchArgument("enable_motion", default_value="false", choices=["false","true"]),
        DeclareLaunchArgument("start_base", default_value="false", choices=["false","true"]),
        RegisterEventHandler(OnProcessExit(target_action=depth, on_exit=[EmitEvent(event=Shutdown(reason="深度相机退出"))])),
        RegisterEventHandler(OnProcessExit(target_action=detector, on_exit=[EmitEvent(event=Shutdown(reason="台阶检测退出"))])),
        depth, detector,
        patrol,
    ])
