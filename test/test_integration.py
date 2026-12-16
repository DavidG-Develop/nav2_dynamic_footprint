"""Exercise real component loading, standalone startup, URDF/TF and Nav2 input."""
import math
import time
import unittest

from geometry_msgs.msg import Polygon, PolygonStamped
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lifecycle_msgs.srv import ChangeState
import pytest
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


URDF = """<robot name="test">
<link name="base_link"><collision><geometry>
<box size="1 1 0.2"/></geometry></collision></link>
<link name="arm"><collision><origin xyz="1 0 0" rpy="0 0 0"/>
<geometry><box size="2 0.2 0.2"/></geometry></collision></link>
<joint name="hinge" type="continuous"><parent link="base_link"/>
<child link="arm"/><axis xyz="0 0 1"/></joint></robot>"""


@pytest.mark.launch_test
def generate_test_description():
    parameters = {'robot_description': URDF, 'transform_tolerance': 0.2}
    standalone = Node(
        package='nav2_dynamic_footprint', executable='dynamic_footprint_node',
        name='standalone', parameters=[{
            'transform_tolerance': 0.2, 'footprint_topic': '/costmap/footprint'}])
    container = ComposableNodeContainer(
        name='test_container', namespace='', package='rclcpp_components',
        executable='component_container', composable_node_descriptions=[ComposableNode(
            package='nav2_dynamic_footprint',
            plugin='nav2_dynamic_footprint::DynamicFootprint', name='composed',
            parameters=[parameters, {'footprint_topic': '/composed_footprint'}]), ComposableNode(
            package='nav2_dynamic_footprint',
            plugin='nav2_dynamic_footprint::DynamicFootprintLifecycle', name='managed_component',
            parameters=[{'transform_tolerance': 0.2,
                         'footprint_topic': '/managed_component_footprint'}])])
    managed_standalone = Node(
        package='nav2_dynamic_footprint', executable='dynamic_footprint_lifecycle_node',
        name='managed_standalone',
        parameters=[parameters, {'footprint_topic': '/managed_standalone_footprint'}])
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='test_manager',
        parameters=[{'autostart': True,
                     'node_names': ['managed_component', 'managed_standalone']}])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': URDF}])
    costmap = Node(
        package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap',
        remappings=[('footprint', '/costmap/footprint'),
                    ('published_footprint', '/costmap/published_footprint')],
        parameters=[{
            'global_frame': 'base_link', 'robot_base_frame': 'base_link',
            'rolling_window': True, 'width': 10, 'height': 10,
            'resolution': 0.1, 'update_frequency': 20.0, 'publish_frequency': 20.0,
            'footprint_padding': 0.0, 'plugins': ['inflation_layer'],
            'inflation_layer.plugin': 'nav2_costmap_2d::InflationLayer',
        }])
    return LaunchDescription([
        standalone, container, rsp, costmap, managed_standalone, manager,
        launch_testing.actions.ReadyToTest(),
    ]), {'standalone': standalone, 'container': container, 'rsp': rsp, 'costmap': costmap}


NODE_TOPICS = ['/costmap/footprint', '/composed_footprint',
               '/managed_component_footprint', '/managed_standalone_footprint']
NAV2_TOPIC = '/costmap/published_footprint'
ALL_TOPICS = NODE_TOPICS + [NAV2_TOPIC]


def bounds(msg):
    polygon = msg.polygon if isinstance(msg, PolygonStamped) else msg
    return (min(p.x for p in polygon.points), max(p.x for p in polygon.points),
            min(p.y for p in polygon.points), max(p.y for p in polygon.points))


class TestFootprint(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('footprint_test')
        self.messages = {}
        self.counts = {}
        self.angle = 0.0
        self.costmap_client = None
        self.footprint_subscriptions = [self.node.create_subscription(
            PolygonStamped if topic == NAV2_TOPIC else Polygon, topic,
            lambda msg, key=topic: self.receive(key, msg), 10) for topic in ALL_TOPICS]
        self.joints = self.node.create_publisher(JointState, '/joint_states', 10)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def receive(self, topic, msg):
        self.messages[topic] = msg
        self.counts[topic] = self.counts.get(topic, 0) + 1

    def spin_without_joints(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    # Keep publishing the joint angle until the predicate holds.
    def wait(self, predicate, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = ['hinge']
            msg.position = [self.angle]
            self.joints.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return True
        return False

    def call(self, client, request):
        self.assertTrue(self.wait(client.service_is_ready))
        future = client.call_async(request)
        self.assertTrue(self.wait(future.done))
        return future.result()

    def costmap_found(self):
        # The standalone costmap's namespace differs between Nav2 versions.
        for service, types in self.node.get_service_names_and_types():
            if (service.startswith('/costmap/') and service.endswith('/change_state')
                    and 'lifecycle_msgs/srv/ChangeState' in types):
                self.costmap_client = self.node.create_client(ChangeState, service)
                return True
        return False

    def transition_costmap(self, *transitions):
        for transition in transitions:
            request = ChangeState.Request()
            request.transition.id = transition
            self.assertTrue(self.call(self.costmap_client, request).success)

    def wait_for_bound(self, topics, index, expected):
        self.assertTrue(self.wait(lambda: all(
            t in self.messages and abs(bounds(self.messages[t])[index] - expected) < 0.001
            for t in topics)))

    # Without joint TF no publisher may emit a partial base-only hull.
    def check_missing_tf_withholds_footprint(self, proc_output, standalone):
        self.spin_without_joints(2.4)
        self.assertNotIn('/costmap/footprint', self.messages)
        self.assertNotIn('/composed_footprint', self.messages)
        proc_output.assertWaitFor('Waiting for first valid footprint:', process=standalone)
        proc_output.assertWaitFor('Footprint still withheld after', process=standalone)

    def activate_costmap(self):
        self.assertTrue(self.wait(self.costmap_found))
        self.transition_costmap(1, 3)  # configure, activate

    def check_lifecycle_manager_bonds(self):
        client = self.node.create_client(Trigger, '/test_manager/is_active')
        self.assertTrue(self.call(client, Trigger.Request()).success,
                        'Nav2 manager failed to form lifecycle bonds')

    # All nodes and the Nav2 costmap must follow the arm from +x to +y.
    def check_footprint_follows_joint(self, proc_output, standalone):
        for angle, index, expected in [(0.0, 1, [-0.5, 2.0, -0.5, 0.5]),
                                       (math.pi / 2, 3, [-0.5, 0.5, -0.5, 2.0])]:
            self.angle = angle
            self.wait_for_bound(ALL_TOPICS, index, 2.0)
            for topic in ALL_TOPICS:
                for actual, value in zip(bounds(self.messages[topic]), expected):
                    self.assertAlmostEqual(actual, value, places=3)
        proc_output.assertWaitFor('Footprint publishing started', process=standalone)

    # Runtime padding must reach the real Nav2 costmap without restarting either node.
    def check_runtime_padding_reaches_costmap(self):
        client = self.node.create_client(
            SetParametersAtomically, '/standalone/set_parameters_atomically')
        for padding in [0.05, 0.0]:
            request = SetParametersAtomically.Request()
            request.parameters = [
                Parameter('footprint_padding', value=padding).to_parameter_msg()]
            self.assertTrue(self.call(client, request).result.successful)
            self.wait_for_bound(['/costmap/footprint', NAV2_TOPIC], 3, 2.0 + padding)

    # Stop joint updates, verify publication stops, then resume them.
    def check_stale_tf_stops_publishing_until_recovery(self, proc_output, standalone):
        self.spin_without_joints(0.7)  # Drain in-flight samples.
        before = [self.counts[t] for t in NODE_TOPICS]
        self.spin_without_joints(0.5)
        self.assertEqual(before, [self.counts[t] for t in NODE_TOPICS])
        proc_output.assertWaitFor('Footprint publishing interrupted:', process=standalone)
        self.angle = 0.0
        self.wait_for_bound(ALL_TOPICS, 1, 2.0)
        proc_output.assertWaitFor('Footprint publishing resumed', process=standalone)

    # Startup is slow, so one test runs all steps. A failure's traceback names the step.
    def test_dynamic_geometry_and_nav2(self, proc_output, standalone):
        self.check_missing_tf_withholds_footprint(proc_output, standalone)
        self.activate_costmap()
        self.check_lifecycle_manager_bonds()
        self.check_footprint_follows_joint(proc_output, standalone)
        self.check_runtime_padding_reaches_costmap()
        self.check_stale_tf_stops_publishing_until_recovery(proc_output, standalone)
        # Release Nav2's update thread and plugins before process shutdown on every distro.
        self.transition_costmap(4, 2, 5)  # deactivate, cleanup, unconfigured shutdown


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):

    # Check that all launched integration processes exit successfully.
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
