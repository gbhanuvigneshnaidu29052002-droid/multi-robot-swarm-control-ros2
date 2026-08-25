import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Resolve paths relative to this launch file's position on the disk
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    package_dir = os.path.dirname(launch_dir)
    
    world_path = os.path.join(package_dir, 'worlds', 'swarm_obstacle.world')

    # Spawning configurations grid locations
    robots = [
        {'name': 'robot1', 'x': '0.0', 'y': '0.0', 'z': '0.02'},
        {'name': 'robot2', 'x': '2.0', 'y': '0.0', 'z': '0.02'},
        {'name': 'robot3', 'x': '0.0', 'y': '2.0', 'z': '0.02'},
        {'name': 'robot4', 'x': '2.0', 'y': '2.0', 'z': '0.02'}
    ]

    ld = LaunchDescription()

    # Get gazebo_ros directory path safely since it is in /opt/ros/humble
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Start Gazebo Server with our custom world path
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world_path}.items()
    )
    ld.add_action(gzserver_cmd)

    # Start Gazebo Client UI
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py'))
    )
    ld.add_action(gzclient_cmd)

    # Automatically iterate and spawn each robot inside its isolated namespace
    turtlebot3_model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
    model_folder = f'turtlebot3_{turtlebot3_model}'
    
    # Standard Humble path for official TB3 model assets
    model_sdf_path = os.path.join(
        '/opt/ros/humble/share/turtlebot3_gazebo/models',
        model_folder,
        'model.sdf'
    )

    import xacro
    urdf_file = os.path.join(
        '/opt/ros/humble/share/turtlebot3_description/urdf',
        f'turtlebot3_{turtlebot3_model}.urdf'
    )
    doc = xacro.process_file(urdf_file, mappings={'namespace': ''})
    robot_desc = doc.toxml()

    for robot in robots:
        namespace = robot['name']
        
        # Robot state publisher to publish 3D URDF model for RViz
        rsp_node = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name=f'rsp_{namespace}',
            namespace=namespace,
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': True,
                'frame_prefix': f'{namespace}/'
            }]
        )

        # Gazebo Entity Spawner node bound to specific namespace
        spawn_robot = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name=f'spawn_entity_{namespace}',
            namespace=namespace,
            arguments=[
                '-entity', namespace,
                '-file', model_sdf_path,
                '-x', robot['x'],
                '-y', robot['y'],
                '-z', robot['z'],
                '-robot_namespace', namespace
            ],
            output='screen'
        )
        
        # Static transform linking the global map frame to each robot's local odom frame
        static_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'static_tf_{namespace}',
            arguments=['0', '0', '0', '0', '0', '0', 'map', f'{namespace}/odom'],
            output='screen'
        )

        ld.add_action(rsp_node)
        ld.add_action(spawn_robot)
        ld.add_action(static_tf)

    return ld
