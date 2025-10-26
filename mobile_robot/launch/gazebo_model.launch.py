import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'mobile_robot'
    
    # --- 1. Define Paths and Arguments ---
    
    # 1.1 Find the XACRO file path
    xacro_file_path = os.path.join(
        get_package_share_directory(pkg_name), 
        'model', 
        'mobile_robot_urdf.xacro' # Assuming this is your main XACRO file
    )
    
    # 1.2 Find the bridge parameters file path
    bridge_params = os.path.join(
        get_package_share_directory(pkg_name),
        'parameters', 
        'bridge_parameters.yaml'
    )
    
    # 1.3 Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # --- 2. XACRO Processing (THE FIX) ---
    # The 'Command' substitution tells the launch system to execute the xacro command 
    # and use its output (the full URDF XML string) as the parameter value.
    robot_description = Command(['xacro ', xacro_file_path])


    # --- 3. Launch Gazebo Sim ---
    gazeboLaunch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ), 
        # Pass use_sim_time=true to the underlying Gazebo launch file
        launch_arguments={'gz_args': ['-r -v -v4 empty.sdf'], 
                          'on_exit_shutdown': 'true',
                          'use_sim_time': use_sim_time}.items()
    )

    # --- 4. ROS Nodes ---

    # 4.1 Robot State Publisher Node
    nodeRobotStatePublisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,  # Now uses the Command substitution
            'use_sim_time': use_sim_time
        }]
    )
    
    # 4.2 Spawn Model Node (using /robot_description topic)
    spawnModelNode = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'mobile_robot_ex', '-topic', 'robot_description'],
        output='screen'
    )
    
    # 4.3 ROS-Gazebo Bridge Node
    start_gazebo_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        # Use Python f-string syntax to correctly pass the config file path as a parameter
        arguments=['--ros-args', '-p', f'config_file:={bridge_params}'],
        output='screen',
    )
    
    # --- 5. Return Launch Description ---
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock if true'),
        
        gazeboLaunch, # Launch Gazebo first
        start_gazebo_ros_bridge,
        nodeRobotStatePublisher,
        spawnModelNode,
    ])
