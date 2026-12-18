import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    paket_yolu = get_package_share_directory('ilk_paketim')
    rviz_dosyasi = os.path.join(paket_yolu, 'rviz', 'park_gorunum.rviz')
    sim_time = {'use_sim_time': True}

    dunya_dosyasi = os.path.join(paket_yolu, 'worlds', 'park_dunyasi.sdf')

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', dunya_dosyasi],
        output='screen'
    )

    kopru = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/lidar2@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        remappings=[
            ('/model/vehicle_blue/cmd_vel', '/cmd_vel'),
            ('/model/vehicle_blue/odometry', '/odom'),
            ('/lidar2', '/lidar'),
        ],
        parameters=[sim_time],
        output='screen'
    )

    otonom_dugum = Node(
        package='ilk_paketim',
        executable='park_kacis',
        parameters=[sim_time],
        output='screen'
    )

    rviz_dugum = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_dosyasi],
        parameters=[sim_time],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        kopru,
        otonom_dugum,
        rviz_dugum
    ])
