"""MARVIS in simulation:  ros2 launch marvis marvis.launch.py [gui:=false] [spawn_x:=0.0 spawn_y:=0.0]
ArduSub SITL + Gazebo reef with a BlueROV2 Heavy + AMROV's drivers and guidance + MARVIS planner, survey and screen.
(A launch file for the real vehicle is NOT written yet.)"""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import subprocess
import xacro


def nvidia_env():
    try:
        if subprocess.run(["nvidia-smi", "-L"], capture_output=True, timeout=5).returncode == 0:
            return {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia", "__VK_LAYER_NV_optimus": "NVIDIA_only"}
    except (OSError, subprocess.TimeoutExpired):
        pass
    return {}


def nodes(context):
    share, amrov = get_package_share_directory("marvis"), get_package_share_directory("amrov_nav")
    uuv = get_package_share_directory("amrov_uuv")
    root = os.environ["MARVIS_ROOT"]
    run = os.path.join(root, "run")
    os.makedirs(run, exist_ok=True)
    world = os.path.join(run, "marvis_reef.world")
    with open(os.path.join(share, "sim", "marvis_reef.world.in")) as f:
        text = f.read().replace("@MESHES@", os.path.join(share, "sim", "meshes"))
    with open(world, "w") as f:
        f.write(text)
    urdf = xacro.process_file(os.path.join(share, "sim", "urdf", "bluerov2_marvis.urdf.xacro"), mappings=dict(film=LaunchConfiguration("film").perform(context))).toxml()
    spawn_x, spawn_y = (LaunchConfiguration(n).perform(context) for n in ("spawn_x", "spawn_y"))
    plugins = [os.path.join(get_package_prefix(p), "lib") for p in ("uuv_gazebo_plugins", "uuv_gazebo_ros_plugins", "uuv_sensor_ros_plugins")]
    params = [os.path.join(amrov, "config", "sim.yaml"), os.path.join(share, "config", "marvis.yaml")]
    port = int(os.environ.get("MARVIS_GUI_PORT", "8082"))
    extra = {"autopilot_link": {"n_thrusters": 8}, "gui": {"port": port}, "survey_node": {"truth_file": os.path.join(share, "sim", "truth.json")}}

    def node(pkg, exe, name=None):
        name = name or exe
        return Node(package=pkg, executable=exe, name=name, parameters=params + ([extra[name]] if name in extra else []), output="screen")

    ap = os.path.realpath(os.environ["ARDUPILOT_HOME"])
    defaults = ",".join([os.path.join(ap, "Tools/autotest/default_params/sub.parm"), os.path.join(amrov, "config", "sitl.parm"), os.path.join(amrov, "config", "heavy.parm")])
    gpu = nvidia_env()
    out = [SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", os.pathsep.join(plugins + [os.environ.get("GAZEBO_PLUGIN_PATH", "")])),
           SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""), SetEnvironmentVariable("GAZEBO_MASTER_URI", "http://127.0.0.1:11357"),
           SetEnvironmentVariable("GAZEBO_IP", "127.0.0.1"), SetEnvironmentVariable("GAZEBO_RESOURCE_PATH", "/usr/share/gazebo-11:" + uuv),
           ExecuteProcess(cmd=["gzserver", "--verbose", world, "-s", "libgazebo_ros_init.so", "-s", "libgazebo_ros_factory.so"], output="screen", additional_env=gpu)]
    if LaunchConfiguration("gui").perform(context) == "true":
        out.append(ExecuteProcess(cmd=["gzclient"], output="screen", additional_env=gpu))
    # the thruster plugin names its topics after the Gazebo entity, so the entity keeps the name the drivers listen on
    out += [Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="bluerov2", parameters=[{"robot_description": urdf, "use_sim_time": True}], output="log"),
            Node(package="gazebo_ros", executable="spawn_entity.py", output="screen", arguments=["-entity", "bluerov2", "-topic", "/bluerov2/robot_description", "-x", spawn_x, "-y", spawn_y, "-z", "-0.3", "-timeout", "90"]),
            ExecuteProcess(cmd=[os.path.join(ap, "build/sitl/bin/ardusub"), "-w", "--model", "JSON", "--speedup", "1", "--slave", "0", "--home", "8.5,79.5,0,0",
                                "--defaults", defaults, "--sim-address=127.0.0.1", "-I0"], cwd=run, output="log"),
            node("marvis", "sim_bridge", "uuv_bridge")]
    out += [node("amrov_nav", n) for n in ("autopilot_link", "dvl_node", "ping360_node", "scan_node", "map3d_node", "mosaic_node", "sonar_pilot_node", "guidance_node")]
    out += [node("marvis", "mission_node"), node("marvis", "survey_node"), node("marvis", "gui")]
    return out


def generate_launch_description():
    args = [("gui", "true"), ("spawn_x", "0.0"), ("spawn_y", "0.0"), ("film", "false")]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=v) for n, v in args] + [OpaqueFunction(function=nodes)])
