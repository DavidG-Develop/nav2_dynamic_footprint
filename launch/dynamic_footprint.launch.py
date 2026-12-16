"""Launch a plain or lifecycle footprint node, standalone or composed."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def start(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    use_lifecycle = argument('use_lifecycle') == 'true'
    namespace = argument('namespace')
    parameters = [
        argument('params_file'), {'use_sim_time': argument('use_sim_time') == 'true'}]
    if argument('use_composition') == 'false':
        executable = (
            'dynamic_footprint_lifecycle_node' if use_lifecycle else 'dynamic_footprint_node')
        return [Node(
            package='nav2_dynamic_footprint', executable=executable,
            name='dynamic_footprint', namespace=namespace, parameters=parameters, output='screen')]

    plugin = 'DynamicFootprintLifecycle' if use_lifecycle else 'DynamicFootprint'
    component = ComposableNode(
        package='nav2_dynamic_footprint', plugin=f'nav2_dynamic_footprint::{plugin}',
        name='dynamic_footprint', namespace=namespace, parameters=parameters)
    container = argument('container_name')
    if container:
        return [LoadComposableNodes(
            target_container=container, composable_node_descriptions=[component])]
    return [ComposableNodeContainer(
        package='rclcpp_components', executable='component_container',
        name='dynamic_footprint_container', namespace=namespace,
        composable_node_descriptions=[component], output='screen')]


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [FindPackageShare('nav2_dynamic_footprint'), 'config', 'footprint.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_lifecycle', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_composition', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'container_name', default_value='',
            description='Existing container to load into; empty starts a dedicated container.'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML file with all footprint node parameters.'),
        OpaqueFunction(function=start),
    ])
