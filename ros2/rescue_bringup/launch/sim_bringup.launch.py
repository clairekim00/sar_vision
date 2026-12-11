"""전체 실행: 브리지 → EKF → 스캔 정합 SLAM → 임무 FSM → 탐색·계획 (+ RViz2).

    ros2 launch rescue_bringup sim_bringup.launch.py                       # sim2d (Unity 없이)
    ros2 launch rescue_bringup sim_bringup.launch.py source:=unity         # Unity (TCP 5005)
    ros2 launch rescue_bringup sim_bringup.launch.py ekf:=robot_localization   # 설치돼 있으면 비교용
    인자: source(sim2d|unity), ekf(custom|robot_localization), rviz(true|false), sim_seed, slip_zones, sim_rate, people(sim2d 요구조자·탐지)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("rescue_bringup")
    ekf_yaml = PathJoinSubstitution([share, "config", "ekf.yaml"])
    rviz_cfg = PathJoinSubstitution([share, "rviz", "rescue_view.rviz"])
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="sim2d"),
        DeclareLaunchArgument("ekf", default_value="custom"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("sim_seed", default_value="0"),
        DeclareLaunchArgument("slip_zones", default_value="6"),
        DeclareLaunchArgument("sim_rate", default_value="1.0"),
        DeclareLaunchArgument("people", default_value="true"),

        Node(package="rescue_bringup", executable="unity_bridge_node", output="screen",
             parameters=[{"source": arg("source"), "sim_seed": arg("sim_seed"),
                          "slip_zones": arg("slip_zones"), "sim_rate": arg("sim_rate"),
                          "people": arg("people")}]),
        # 센서 장착 위치 (Unity: LidarSensor.height 0.8 m·로봇 중심, IMU 로봇 중심, RobotCamera는 Pan/Tilt 위)
        # shortcut: 카메라는 Pan/Tilt로 따로 돌지만 정면 고정으로 둠, 카메라 프레임을 RViz에 정확히 띄울 때 joint TF로 바꿈
        *[Node(package="tf2_ros", executable="static_transform_publisher", name=f"tf_{child}",
               arguments=["--x", x, "--y", "0", "--z", z, "--frame-id", "base_link", "--child-frame-id", child])
          for child, x, z in (("laser_frame", "0", "0.8"), ("imu_link", "0", "0"), ("camera_link", "0.03", "1.48"))],
        Node(package="rescue_localization", executable="ekf_node", output="screen",
             parameters=[ekf_yaml], condition=LaunchConfigurationEquals("ekf", "custom")),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[ekf_yaml], remappings=[("odometry/filtered", "/odometry/filtered")],
             condition=LaunchConfigurationEquals("ekf", "robot_localization")),
        Node(package="rescue_localization", executable="custom_slam_node", output="screen"),
        Node(package="rescue_perception", executable="victim_detector_node", output="screen"),
        Node(package="rescue_perception", executable="mission_manager_node", output="screen"),
        Node(package="rescue_navigation", executable="custom_planner_node", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], condition=IfCondition(arg("rviz"))),
    ])
