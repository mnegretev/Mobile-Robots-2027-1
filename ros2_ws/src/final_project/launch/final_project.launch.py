#
# FINAL PROJECT - Robot de servicio con órdenes por voz
#
# Uso (con el simulador ya corriendo: ros2 launch house_simul house_simul.launch.py):
#   ros2 launch final_project final_project.launch.py
# Argumentos útiles:
#   use_llm:=false          -> no usa Ollama (preguntas abiertas responden "no sé")
#   speech:=false           -> no lanza Whisper/Piper (para probar con /final_project/text_command)
#   vision_exec:=<nombre>   -> ejecutable de tu nodo YOLO dentro del paquete obj_recognizer
#   ik_exec:=<nombre>       -> ejecutable de tu nodo de IK dentro del paquete ik_numeric
#   Para usar palabra de activación: ros2 param set /voice_commander wake_word robot
#
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    navig_utils_pkg  = get_package_share_directory('navig_utils')
    rviz_config_file = os.path.join(navig_utils_pkg, 'rviz', 'motion_planning.rviz')
    map_config_file  = os.path.join(navig_utils_pkg, 'maps', 'appartment.yaml')
    knowledge_file   = os.path.join(get_package_share_directory('final_project'), 'config', 'knowledge.yaml')

    args = [
        DeclareLaunchArgument('use_llm', default_value='true'),
        DeclareLaunchArgument('llm_model', default_value='llama3'),
        DeclareLaunchArgument('speech', default_value='true'),
        DeclareLaunchArgument('vision', default_value='true'),
        DeclareLaunchArgument('vision_exec', default_value='obj_recognizer'),
        DeclareLaunchArgument('ik_exec', default_value='nr'),
        DeclareLaunchArgument('knowledge_file', default_value=knowledge_file),
    ]

    lira_gui_node = Node(name='lira_gui', package='lira_gui', executable='lira_gui_node',
                         parameters=[{'use_sim_time': True}])
    rviz2_node = Node(package='rviz2', executable='rviz2', name='rviz2',
                      arguments=['-d', rviz_config_file, '--ros-args', '-p', 'use_sim_time:=True'])
    map_server_node = Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                           parameters=[{'yaml_filename': map_config_file}, {'use_sim_time': True}])
    amcl_node = Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                     parameters=[{'base_frame_id': 'base_link'}, {'set_initial_pose': True}, {'use_sim_time': True},
                                 {'alpha1': 0.01}, {'alpha2': 0.01}, {'alpha3': 0.1}, {'alpha4': 0.1}])
    nav2_util_node = Node(package='nav2_util', executable='lifecycle_bringup', name='lifecycle_bringup',
                          output='screen', arguments=['map_server', 'amcl'])
    cost_map_node = Node(package='mapping', executable='cost_map', name='cost_map', output='screen',
                         parameters=[{'inflation_radius': 0.2}, {'cost_radius': 0.5}])
    a_star_node = Node(package='path_planner', executable='a_star', name='a_star', output='screen',
                       parameters=[{'diagonals': True}])
    path_smoothing_node = Node(package='path_planner', executable='path_smoothing', name='path_smoothing',
                               output='screen', parameters=[{'w1': 0.95}, {'w2': 0.05}])
    pure_pursuit_node = Node(package='path_follower', executable='pure_pursuit', name='pure_pursuit',
                             output='screen', parameters=[{'alpha': 0.1}, {'beta': 0.1}, {'use_sim_time': True}])
    ik_node = Node(package='ik_numeric', executable=LaunchConfiguration('ik_exec'), name='ik_numeric',
                   output='screen', parameters=[{'use_sim_time': True}, {'N': 10000}])

    # --- Nuevos nodos del proyecto final ---
    vision_node = Node(package='obj_recognizer', executable=LaunchConfiguration('vision_exec'),
                       name='obj_recognizer', output='screen',
                       condition=IfCondition(LaunchConfiguration('vision')))
    asr_node = Node(package='speech2text', executable='faster_whisper_asr', name='faster_whisper_asr',
                    output='screen', condition=IfCondition(LaunchConfiguration('speech')))
    tts_node = Node(package='text2speech', executable='t2s', name='text2speech', output='screen',
                    condition=IfCondition(LaunchConfiguration('speech')))
    voice_commander_node = Node(
        package='final_project', executable='voice_commander', name='voice_commander', output='screen',
        parameters=[{'use_sim_time': True},
                    {'knowledge_file': LaunchConfiguration('knowledge_file')},
                    {'use_llm': LaunchConfiguration('use_llm')},
                    {'llm_model': LaunchConfiguration('llm_model')}])

    return LaunchDescription(args + [
        lira_gui_node,
        rviz2_node,
        map_server_node,
        amcl_node,
        TimerAction(period=5.0, actions=[nav2_util_node]),
        cost_map_node,
        a_star_node,
        path_smoothing_node,
        pure_pursuit_node,
        ik_node,
        vision_node,
        tts_node,
        asr_node,
        TimerAction(period=8.0, actions=[voice_commander_node]),
    ])
