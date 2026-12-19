"""Exercise every launch mode, including loading into an existing container."""
import json
import math
from pathlib import Path
import tempfile
import time
import unittest

from geometry_msgs.msg import Polygon, PolygonStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lifecycle_msgs.srv import ChangeState
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


MODES = [
    ('plain_standalone', False, False, False),
    ('managed_standalone', True, False, False),
    ('plain_component', False, True, False),
    ('managed_component', True, True, False),
    ('plain_existing', False, True, True),
    ('managed_existing', True, True, True),
]

DEFAULT_MODES = [('default_standalone', False), ('default_component', True)]


@pytest.mark.launch_test
def generate_test_description():
    temporary = tempfile.TemporaryDirectory(prefix='footprint-launch-test-')
    base = "<collision><geometry><box size='2 1 1'/></geometry></collision>"
    arms = ''.join(
        f"<collision><origin xyz='0.8 {side * 0.8} 0' rpy='0 0 {side * math.pi / 4}'/>"
        "<geometry><box size='2 0.2 0.2'/></geometry></collision>" for side in (-1, 1))
    launch_file = Path(__file__).resolve().parents[1] / 'launch' / 'dynamic_footprint.launch.py'
    actions = [ComposableNodeContainer(
        package='rclcpp_components', executable='component_container',
        name='shared_container', namespace='')]
    for name, lifecycle, composed, existing in MODES:
        collisions = base + arms if existing else base
        params_file = Path(temporary.name) / f'{name}.yaml'
        # JSON is valid YAML.
        params_file.write_text(json.dumps({'/**': {'ros__parameters': {
            'robot_description':
                f"<robot name='test'><link name='base_link'>{collisions}</link></robot>",
            'publish_stamped_footprint': lifecycle or composed,
            'enable_concave': existing,
            'footprint_topic': 'footprint',
            'footprint_padding': 0.05,
        }}}))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)), launch_arguments={
                'namespace': name,
                'use_lifecycle': str(lifecycle).lower(),
                'use_composition': str(composed).lower(),
                'container_name': '/shared_container' if existing else '',
                'params_file': str(params_file),
            }.items()))
    for name, composed in DEFAULT_MODES:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)), launch_arguments={
                'namespace': name,
                'use_lifecycle': 'false',
                'use_composition': str(composed).lower(),
                'container_name': '',
                'use_sim_time': 'true',
                # Includes share launch configurations, so restore the default explicitly.
                'params_file': str(launch_file.parents[1] / 'config' / 'footprint.yaml'),
            }.items()))
    return LaunchDescription(actions + [launch_testing.actions.ReadyToTest()]), {
        'temporary': temporary,
    }


class TestModes(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('launch_modes_observer')
        self.messages = {}
        self.counts = {}

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def receive(self, name, msg):
        self.messages[name] = msg
        self.counts[name] = self.counts.get(name, 0) + 1

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, predicate):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return True
        return False

    def call(self, client, request):
        self.assertTrue(self.wait(client.service_is_ready))
        future = client.call_async(request)
        self.assertTrue(self.wait(future.done))
        return future.result()

    def transition(self, clients, transition_id):
        for client in clients.values():
            request = ChangeState.Request()
            request.transition.id = transition_id
            self.assertTrue(self.call(client, request).success)

    def check_only_plain_nodes_publish_before_activation(self, clients):
        self.assertTrue(self.wait(lambda: all(
            name in self.messages for name, lifecycle, *_ in MODES if not lifecycle)))
        self.transition(clients, 1)  # Configure, still no publication.
        self.spin_for(0.3)
        for name in clients:
            self.assertNotIn(name, self.messages)

    def check_managed_nodes_publish_after_activation(self, clients):
        self.transition(clients, 3)  # Activate.
        self.assertTrue(self.wait(lambda: len(self.messages) == len(MODES)))

    def check_outlines(self):
        for name, _, _, existing in MODES:
            msg = self.messages[name]
            if isinstance(msg, PolygonStamped):
                self.assertEqual(msg.header.frame_id, 'base_link')
                self.assertGreater(msg.header.stamp.sec, 0)
                msg = msg.polygon
            if existing:
                self.check_concave_outline(msg)
            else:
                self.assertEqual(len(msg.points), 4)
                self.assertAlmostEqual(max(p.x for p in msg.points), 1.05, places=6)
                self.assertAlmostEqual(max(p.y for p in msg.points), 0.55, places=6)

    # Both padded arms meet the front of the base at the edges of the gap.
    def check_concave_outline(self, msg):
        inner_x = 0.55 + 0.15 * math.sqrt(2)
        for side in (-1, 1):
            self.assertTrue(any(
                abs(p.x - inner_x) < 1e-5 and abs(p.y - side * 0.55) < 1e-5
                for p in msg.points))
        self.assertAlmostEqual(
            max(p.x for p in msg.points), 0.8 + 1.2 / math.sqrt(2), places=5)

    def check_managed_nodes_stop_after_deactivation(self, clients):
        self.transition(clients, 4)  # Deactivate.
        self.spin_for(0.2)
        before = {name: self.counts[name] for name in clients}
        self.spin_for(0.3)
        self.assertEqual(before, {name: self.counts[name] for name in clients})

    # Exercise all launch modes, padding, namespaces, and lifecycle publication gating.
    def test_modes(self):
        subscriptions = [self.node.create_subscription(
            PolygonStamped if lifecycle or composed else Polygon, f'/{name}/footprint',
            lambda msg, name=name: self.receive(name, msg), 10)
            for name, lifecycle, composed, _ in MODES]
        self.assertEqual(len(subscriptions), len(MODES))
        clients = {
            name: self.node.create_client(ChangeState, f'/{name}/dynamic_footprint/change_state')
            for name, lifecycle, *_ in MODES if lifecycle}
        self.check_only_plain_nodes_publish_before_activation(clients)
        self.check_managed_nodes_publish_after_activation(clients)
        self.check_outlines()
        self.check_managed_nodes_stop_after_deactivation(clients)
        self.transition(clients, 2)  # Cleanup.

    # The installed params file and the default relative topics must follow the namespace.
    def test_default_params_in_namespace(self):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        endpoints = []
        for name, _ in DEFAULT_MODES:
            endpoints.append(self.node.create_subscription(
                Polygon, f'/{name}/dynamic_footprint',
                lambda msg, name=name: self.receive(name, msg), 10))
            publisher = self.node.create_publisher(String, f'/{name}/robot_description', latched)
            publisher.publish(String(data=(
                "<robot name='test'><link name='base_link'><collision><geometry>"
                "<box size='2 1 1'/></geometry></collision></link></robot>")))
            endpoints.append(publisher)
        self.assertTrue(self.wait(lambda: len(self.messages) == len(DEFAULT_MODES)))
        for msg in self.messages.values():
            self.assertAlmostEqual(max(p.x for p in msg.points), 1.0, places=6)
        for name, _ in DEFAULT_MODES:
            client = self.node.create_client(
                GetParameters, f'/{name}/dynamic_footprint/get_parameters')
            response = self.call(client, GetParameters.Request(names=['use_sim_time']))
            self.assertTrue(response.values[0].bool_value)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):

    # Check clean process exits and remove the temporary URDF directory.
    def test_exit(self, proc_info, temporary):
        try:
            launch_testing.asserts.assertExitCodes(proc_info)
        finally:
            temporary.cleanup()
