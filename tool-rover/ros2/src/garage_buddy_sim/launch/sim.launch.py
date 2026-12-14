"""Tool rover in the owner's garage: Gazebo Harmonic + robot_state_publisher + bridge + RViz (+ SLAM).

  ros2 launch garage_buddy_sim sim.launch.py                  # sim, RViz
  ros2 launch garage_buddy_sim sim.launch.py slam:=true       # and build a map while you drive
  ros2 launch garage_buddy_sim sim.launch.py cameras:=false   # lighter: no eye cameras
  ros2 launch garage_buddy_sim sim.launch.py gui:=false       # Gazebo without its window (RViz only)
Drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
Arm:    ros2 run garage_buddy_sim rover_pose tray_middle      (or: look, turn)
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue



def wsl_gpu():
    """Under WSL, draw with the GPU. Left alone, Mesa falls back to llvmpipe (the CPU): on 2026-12-14 Gazebo, its two
    eye cameras and RViz then filled all 8 cores, the sim ran at 0.6x real time and RViz froze. With the D3D12 driver on
    the NVIDIA card: real time, cameras at their 15 Hz, Gazebo at 80% of one core. Without a name Mesa picks the
    Intel iGPU. Nothing changes off WSL (no /dev/dxg) or if GALLIUM_DRIVER is already set."""
    if not os.path.exists("/dev/dxg") or "GALLIUM_DRIVER" in os.environ:
        return []
    return [SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12"),
            SetEnvironmentVariable("MESA_D3D12_DEFAULT_ADAPTER_NAME", os.environ.get("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA"))]


def generate_launch_description():
    pkg = get_package_share_directory("garage_buddy_sim")
    # the rover's home pose on its dock, written by tools/make_garage_world.py with the world
    with open(os.path.join(pkg, "worlds", "garage_home.json")) as f:
        h = json.load(f)
    HOME = dict(x=str(h["x"]), y=str(h["y"]), Y=str(h["yaw"]))
    world = LaunchConfiguration("world")
    cameras = LaunchConfiguration("cameras")
    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")
    slam = LaunchConfiguration("slam")

    description = ParameterValue(
        Command(["xacro ", os.path.join(pkg, "urdf", "tool_rover.urdf.xacro"), " cameras:=", cameras]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": PythonExpression(["'-r -v 2 ' + ('' if '", gui, "' == 'true' else '-s ') + '", world, "'"]),
                          "on_exit_shutdown": "true"}.items())

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "tool_rover",
                            "-x", HOME["x"], "-y", HOME["y"], "-z", "0.002", "-Y", HOME["Y"]])

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": description, "use_sim_time": True}])

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml"), "use_sim_time": True}])
    bridge_cams = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", name="camera_bridge",
                       condition=IfCondition(cameras),
                       parameters=[{"config_file": os.path.join(pkg, "config", "bridge_cameras.yaml"), "use_sim_time": True}])

    rviz = Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(use_rviz),
                arguments=["-d", os.path.join(pkg, "config", "rover.rviz")], parameters=[{"use_sim_time": True}])

    # slam_toolbox is a lifecycle node in Jazzy: its own launch file configures and activates it
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
        condition=IfCondition(slam),
        launch_arguments={"slam_params_file": os.path.join(pkg, "config", "slam.yaml"), "use_sim_time": "true"}.items())

    return LaunchDescription(wsl_gpu() + [
        DeclareLaunchArgument("world", default_value=os.path.join(pkg, "worlds", "garage.sdf")),
        DeclareLaunchArgument("cameras", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("slam", default_value="false"),
        # meshes: package://garage_buddy_sim/... and model://rover_dock
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg)),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(pkg, "models")),
        gz, rsp, spawn, bridge, bridge_cams, rviz, slam_node,
    ])
