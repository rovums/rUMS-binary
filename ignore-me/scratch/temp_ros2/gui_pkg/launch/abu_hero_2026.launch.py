"""
========================================================================
LAUNCH FILE: abu_hero_2026.launch.py
========================================================================
Menjalankan semua node sekaligus:
  1. dashboard (lidar_pkg) - Dashboard utama, Lidar, STM32 serial, auto control
  2. spearhead (yolo_node) - YOLO spearhead detection + UDP sender ke dashboard
  3. kfs       (yolo_node) - YOLO KFS detection (opsional, jalankan manual)

Cara penggunaan:
  source /home/rr-abu-hero/Desktop/ROS_BERHASIL/install/setup.bash
  ros2 launch gui_pkg abu_hero_2026.launch.py

Atau untuk menjalankan node satu per satu:
  ros2 run gui_pkg dashboard
  ros2 run yolo_node spearhead
  ros2 run yolo_node kfs
========================================================================
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Argument: aktifkan YOLO spearhead (default: true)
    use_yolo_arg = DeclareLaunchArgument(
        'use_yolo',
        default_value='true',
        description='Aktifkan node YOLO Spearhead'
    )
    # Argument: aktifkan KFS (default: false, jalankan manual saat diperlukan)
    use_kfs_arg = DeclareLaunchArgument(
        'use_kfs',
        default_value='false',
        description='Aktifkan node YOLO KFS'
    )

    # Node 1: Dashboard utama (Lidar + STM32 + Auto Control + Web UI)
    dashboard_node = Node(
        package='gui_pkg',
        executable='dashboard',
        name='robot_dashboard',
        output='screen',
        emulate_tty=True,
    )

    # Node 2: YOLO Spearhead Detection (+ UDP sender ke dashboard)
    spearhead_node = Node(
        package='yolo_node',
        executable='spearhead',
        name='yolo_spearhead',
        output='screen',
        emulate_tty=True,
    )

    # Node 3: STM32 Serial Bridge
    bridge_node = Node(
        package='gui_pkg',
        executable='stm32_bridge',
        name='stm32_bridge',
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        use_yolo_arg,
        use_kfs_arg,
        LogInfo(msg="=== ABU HERO 2026 — Launching ROS 2 nodes ==="),
        LogInfo(msg="  Dashboard: http://localhost:5001"),
        LogInfo(msg="  YOLO Web : http://localhost:5002"),
        LogInfo(msg="============================================"),
        dashboard_node,
        spearhead_node,
        bridge_node,
    ])
