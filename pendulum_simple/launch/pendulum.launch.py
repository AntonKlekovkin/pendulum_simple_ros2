import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
import xacro
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory, get_package_prefix

def generate_launch_description():
    current_world = 'my_empty'
        
    pkg_path = os.path.join(get_package_share_directory("pendulum_simple"))
    world_path = os.path.join(pkg_path, 'worlds', current_world + '.sdf')
    
    urdf_path = PathJoinSubstitution(
        [FindPackageShare("pendulum_simple"), "urdf", "pendulum.urdf.xacro"]
    )

    #pkg_dir = get_package_share_directory('pendulum_simple')
    pkg_prefix = get_package_prefix('pendulum_simple')
    
    # Путь к библиотекам плагина
    plugin_path = os.path.join(pkg_prefix, 'lib')
    
    # Установить переменную окружения для Gazebo
    gz_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=plugin_path
    )

    pitchArgument = DeclareLaunchArgument(
            name='P', 
            default_value='0.0',
            description='Pitch'
        )
    simTimeArg = DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use sim time if true')

    gz = ExecuteProcess(            
            cmd=['gz sim -r -v 4 ' + world_path],
            output='screen',
            shell=True  
        )
    
    # Process the URDF file
    urdf_file = os.path.join(pkg_path,'urdf','pendulum.urdf.xacro')
    robot_description_config = xacro.process_file(urdf_file)
    
    # Create a robot_state_publisher node
    params = {'robot_description': robot_description_config.toxml(), 'use_sim_time': True}
    # node_robot_state_publisher = Node(
    #     package='robot_state_publisher',
    #     executable='robot_state_publisher',
    #     output='screen',
    #     parameters=[params]
    # )

    node_joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{
            'source_list': ['joint_states_source'],  # откуда брать данные
            'rate': 50  # частота публикации
            }]
        )
    
    node_robot_state_publisher= Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'use_sim_time': True,
                    'robot_description': Command(['xacro ', urdf_path]),
                    'publish_frequency': 50.0,  # Частота публикации (Гц)
                    'ignore_timestamp': False,  # Игнорировать временные метки
                    'frame_prefix': ''  # Префикс для фреймов
                }
            ]
        )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            #'-world', current_world,
            '-name', 'pendulum',
            '-topic', 'robot_description',
            'allow_renaming', 'true',
            '-x', '0.0', '-y', '0.0', '-z', '0.5', '-P',LaunchConfiguration('P')
        ],
        output='screen',
        parameters=[{
        'use_sim_time': True  
        }]
    )

    delayed_spawn = TimerAction(
        period=3.0,
        actions=[spawn]
    )
    
    
    return LaunchDescription([
        simTimeArg,
        pitchArgument,
        gz_plugin_path,
        gz,
        #node_joint_state_publisher,
        node_robot_state_publisher,
        delayed_spawn
    ])