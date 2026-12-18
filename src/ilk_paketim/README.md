# ilk_paketim
Gazebo Harmonic + RViz2 ile otonom engelden kaçan robot (ROS 2 Jazzy).

## Çalıştırma
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch ilk_paketim park_dunyasi.launch.py   # park dünyası, park_kacis düğümü
ros2 launch ilk_paketim test_odasi.launch.py     # kendi URDF robotu, otonom_kacis düğümü
