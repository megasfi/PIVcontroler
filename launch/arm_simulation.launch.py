import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

def generate_launch_description():
    # 1. パス設定
    pkg_share = get_package_share_directory('particle_arm_control')
    world_path = os.path.join(pkg_share, 'worlds', 'rain_world.sdf')
    arm_sdf_path = os.path.join(pkg_share, 'models', 'sample_arm.sdf')

    # 2. 【環境変数の自動設定】
    current_gz_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    set_gz_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/jazzy/lib:' + current_gz_path
    )

    # 3. Gazeboシミュレータの起動
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', world_path],
        output='screen'
    )

    # 4. ロボット設計図 (robot_description) のパブリッシュノード
    with open(arm_sdf_path, 'r') as f:
        robot_desc = f.read()
        
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]
    )

    # 5. アームモデルをGazebo空間に投入するノード
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'sample_arm'],
        output='screen'
    )

    # 6. 【トピックブリッジ】時計とカメラ映像の架け橋
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # 7. 【コントローラー自動有効化＆Pythonノード起動：数珠つなぎリレー】
    
    # 第一走者：アーム投入完了 ➔ joint_state_broadcaster を起動
    spawn_broadcaster = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', 'joint_state_broadcaster'],
        output='screen'
    )
    load_joint_state = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[spawn_broadcaster]
        )
    )

    # 第二走者：broadcaster完了 ➔ arm_position_controller を起動
    spawn_arm_controller = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', 'arm_position_controller'],
        output='screen'
    )
    
    # 第三走者（★追加）：アームコントローラーの有効化が完了したら、最後にPythonノード群を一斉に起動！
    # ※Jazzy環境に合わせて `use_sim_time: True` をしっかり持たせます
    flow_publisher_node = Node(
        package='particle_arm_control',
        executable='flow_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    arm_flow_controller_node = Node(
        package='particle_arm_control',
        executable='arm_flow_controller',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    load_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_broadcaster,
            on_exit=[
                spawn_arm_controller,
                # アームの起動コマンドと同時に、Pythonノードのトリガーもここに引き金を仕込みます
                RegisterEventHandler(
                    event_handler=OnProcessExit(
                        target_action=spawn_arm_controller,
                        on_exit=[flow_publisher_node, arm_flow_controller_node]
                    )
                )
            ]
        )
    )

    # すべての要素を登録
    return LaunchDescription([
        set_gz_plugin_path,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        bridge,
        load_joint_state,
        load_arm_controller
    ])
