import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

def generate_launch_description():
    paket_yolu = get_package_share_directory('ilk_paketim')
    urdf_dosyasi = os.path.join(paket_yolu, 'urdf', 'benim_robotum.urdf')
    dunya_dosyasi = os.path.join(paket_yolu, 'worlds', 'test_odasi.sdf')
    rviz_dosyasi = os.path.join(paket_yolu, 'rviz', 'robot_gorunum.rviz')

    with open(urdf_dosyasi, 'r') as f:
        robot_tanimi = f.read()

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', dunya_dosyasi],
        output='screen'
    )

    robotu_indir = TimerAction(
        period=2.5,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-world', 'test_odasi',
                    '-name', 'benim_robotum',
                    '-file', urdf_dosyasi,
                    '-x', '0.0',
                    '-y', '0.0',
                    '-z', '0.2'
                ],
                output='screen'
            )
        ]
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_tanimi, 'use_sim_time': True}],
        output='screen'
    )

    kopru = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    otonom_dugum = Node(
        package='ilk_paketim',
        executable='otonom_kacis',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    rviz_dugum = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_dosyasi],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robotu_indir,
        robot_state_pub,
        kopru,
        otonom_dugum,
        rviz_dugum
    ])
