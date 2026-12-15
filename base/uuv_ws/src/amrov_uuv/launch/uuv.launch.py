"""ros2 launch amrov_uuv uuv.launch.py [gui:=false] [z:=-0.1] [world:=pool|reef]  -  BlueROV2 Heavy + Ping360 + DVL in UUV Simulator (Gazebo 11)."""
import os, subprocess
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nvidia_env():
    try:
        if subprocess.run(["nvidia-smi", "-L"], capture_output=True, timeout=5).returncode == 0:
            return {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia", "__VK_LAYER_NV_optimus": "NVIDIA_only"}
    except (OSError, subprocess.TimeoutExpired):
        pass
    return {}


def generate_launch_description():
    share = get_package_share_directory("amrov_uuv")
    world = [os.path.join(share, "worlds", "amrov_"), LaunchConfiguration("world"), ".world"]
    urdf = xacro.process_file(os.path.join(share, "urdf", "bluerov2_heavy.urdf.xacro"), mappings={"film": os.environ.get("AMROV_FILM", "false")}).toxml()
    plugins = [os.path.join(get_package_prefix(p), "lib") for p in ("uuv_gazebo_plugins", "uuv_gazebo_ros_plugins", "uuv_sensor_ros_plugins")]
    env = [SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", os.pathsep.join(plugins + [os.environ.get("GAZEBO_PLUGIN_PATH", "")])),
           SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),          # nothing is downloaded at run time
           SetEnvironmentVariable("GAZEBO_MASTER_URI", "http://127.0.0.1:11356"),
           SetEnvironmentVariable("GAZEBO_IP", "127.0.0.1"),
           SetEnvironmentVariable("GAZEBO_RESOURCE_PATH", "/usr/share/gazebo-11:" + share)]       # colours such as Gazebo/Yellow
    gpu = nvidia_env()
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("z", default_value="-0.1"),
        DeclareLaunchArgument("world", default_value="pool"),
        *env,
        ExecuteProcess(cmd=["gzserver", "--verbose", world, "-s", "libgazebo_ros_init.so", "-s", "libgazebo_ros_factory.so"], output="screen", additional_env=gpu),
        ExecuteProcess(cmd=["gzclient"], condition=IfCondition(LaunchConfiguration("gui")), output="screen", additional_env=gpu),
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="bluerov2",
             parameters=[{"robot_description": urdf, "use_sim_time": True}], output="screen"),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-entity", "bluerov2", "-topic", "/bluerov2/robot_description", "-z", LaunchConfiguration("z"), "-timeout", "90"]),
    ])
