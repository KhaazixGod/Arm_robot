import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_bringup = 'robot_bringup'
    pkg_hardware = 'robot_hardware'
    
    # Đường dẫn file URDF (Đã bao gồm thông số camera cố định)
    urdf_file_path = os.path.join(get_package_share_directory(pkg_bringup), 'urdf', 'robot.urdf')
    with open(urdf_file_path, 'r') as infp:
        robot_desc = infp.read()

    # Cấu hình RealSense - Sử dụng bản ổn định nhất
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ]),
        launch_arguments={
            'pointcloud.enable': 'true',
            'align_depth.enable': 'true',
            'pointcloud.ordered_pc': 'true',
        }.items()
    )

    return LaunchDescription([
        # 1. Robot State Publisher: Công bố mô hình robot và vị trí camera cố định
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        
        # 2. Real Robot Node: Kết nối Serial với ESP32
        Node(
            package=pkg_hardware,
            executable='real_robot_node',
            name='real_robot_node',
            output='screen'
        ),

        # 3. RealSense Camera Driver
        realsense_launch,

        # 4. PointCloud Filter: Giữ lại các điểm ảnh trong phạm vi 1m
        Node(
            package=pkg_hardware,
            executable='pc_filter_node',
            name='pc_filter_node',
            output='screen'
        ),

        # 5. RViz2: Giao diện hiển thị 3D
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])