"""实机相机接入：MaixCAM2 / USB 相机 -> /camera/image_raw。

用法：
    # MaixCAM2 推流（未标定，按视场角估算内参）
    ros2 launch energy_vision camera_real.launch.py \
      source:=rtsp://192.168.1.100:8554/live hfov_deg:=70.0

    # 已标定
    ros2 launch energy_vision camera_real.launch.py \
      source:=rtsp://192.168.1.100:8554/live calib_file:=$HOME/ost.yaml

    # USB 摄像头
    ros2 launch energy_vision camera_real.launch.py source:=0

    # 连检测与瞄准一起起
    ros2 launch energy_vision camera_real.launch.py source:=0 use_detector:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    source = LaunchConfiguration('source')
    hfov = LaunchConfiguration('hfov_deg')
    calib = LaunchConfiguration('calib_file')
    use_detector = LaunchConfiguration('use_detector')
    fire_mode = LaunchConfiguration('fire_mode')

    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='0',
                              description='0=USB 设备号；或 rtsp://... 或 udp://...'),
        DeclareLaunchArgument('hfov_deg', default_value='70.0',
                              description='未标定时的水平视场角（MaixCAM2 宽镜头约 70~90）'),
        DeclareLaunchArgument('calib_file', default_value='',
                              description='camera_calibration 生成的 ost.yaml'),
        DeclareLaunchArgument('use_detector', default_value='false'),
        DeclareLaunchArgument('fire_mode', default_value='1'),

        Node(package='energy_vision', executable='camera_bridge',
             name='camera_bridge', output='screen',
             parameters=[{'source': source, 'hfov_deg': hfov, 'calib_file': calib}]),

        Node(package='energy_vision', executable='yolo_target_node',
             condition=IfCondition(use_detector), output='screen'),

        Node(package='energy_vision', executable='pose_aim_node',
             condition=IfCondition(use_detector), output='screen',
             parameters=[{'fire_mode': fire_mode}]),
    ])
