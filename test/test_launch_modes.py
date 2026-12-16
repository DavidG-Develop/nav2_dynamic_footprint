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
            'use_stamped_polygon': lifecycle or composed,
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

    # Exercise all launch modes, padding, namespaces, and lifecycle publication gating.
    def test_modes(self):
        rclpy.init()
        node = rclpy.create_node('launch_modes_observer')
        counts = {}
        messages = {}

        def receive(name, msg):
            counts[name] = counts.get(name, 0) + 1
            messages[name] = msg

        subscriptions = [node.create_subscription(
            PolygonStamped if lifecycle or composed else Polygon, f'/{name}/footprint',
            lambda msg, name=name: receive(name, msg), 10)
            for name, lifecycle, composed, _ in MODES]
        self.assertEqual(len(subscriptions), len(MODES))

        def wait(predicate):
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
                if predicate():
                    return True
            return False

        def transition(client, transition_id):
            request = ChangeState.Request()
            request.transition.id = transition_id
            future = client.call_async(request)
            self.assertTrue(wait(future.done))
            self.assertTrue(future.result().success)

        try:
            self.assertTrue(wait(lambda: all(
                name in messages for name, lifecycle, *_ in MODES if not lifecycle)))
            clients = {}
            for name, lifecycle, *_ in MODES:
                if lifecycle:
                    self.assertNotIn(name, messages)
                    client = node.create_client(
                        ChangeState, f'/{name}/dynamic_footprint/change_state')
                    self.assertTrue(wait(client.service_is_ready))
                    transition(client, 1)  # Configure, still no publication.
                    clients[name] = client
            deadline = time.monotonic() + 0.3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            for name in clients:
                self.assertNotIn(name, messages)
                transition(clients[name], 3)  # Activate.
            self.assertTrue(wait(lambda: len(messages) == len(MODES)))
            for name, _, _, existing in MODES:
                msg = messages[name]
                if isinstance(msg, PolygonStamped):
                    self.assertEqual(msg.header.frame_id, 'base_link')
                    self.assertGreater(msg.header.stamp.sec, 0)
                    msg = msg.polygon
                if existing:
                    # Both padded arms meet the front of the base at the edges of the gap.
                    inner_x = 0.55 + 0.15 * math.sqrt(2)
                    for side in (-1, 1):
                        self.assertTrue(any(
                            abs(p.x - inner_x) < 1e-5 and abs(p.y - side * 0.55) < 1e-5
                            for p in msg.points))
                    self.assertAlmostEqual(max(p.x for p in msg.points),
                                           0.8 + 1.2 / math.sqrt(2), places=5)
                    continue
                self.assertEqual(len(msg.points), 4)
                self.assertAlmostEqual(max(p.x for p in msg.points), 1.05, places=6)
                self.assertAlmostEqual(max(p.y for p in msg.points), 0.55, places=6)
            for client in clients.values():
                transition(client, 4)  # Deactivate.
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            before = {name: counts[name] for name in clients}
            deadline = time.monotonic() + 0.3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            self.assertEqual(before, {name: counts[name] for name in clients})
            for client in clients.values():
                transition(client, 2)  # Cleanup.
        finally:
            node.destroy_node()
            rclpy.shutdown()

    # The installed params file and the default relative topics must follow the namespace.
    def test_default_params_in_namespace(self):
        rclpy.init()
        node = rclpy.create_node('default_params_observer')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        messages = {}
        clients = []
        endpoints = []
        try:
            for name, _ in DEFAULT_MODES:
                endpoints.append(node.create_subscription(
                    Polygon, f'/{name}/dynamic_footprint',
                    lambda msg, name=name: messages.update({name: msg}), 10))
                publisher = node.create_publisher(String, f'/{name}/robot_description', latched)
                publisher.publish(String(data=(
                    "<robot name='test'><link name='base_link'><collision><geometry>"
                    "<box size='2 1 1'/></geometry></collision></link></robot>")))
                endpoints.append(publisher)
                clients.append(node.create_client(
                    GetParameters, f'/{name}/dynamic_footprint/get_parameters'))
            deadline = time.monotonic() + 15
            while len(messages) < len(DEFAULT_MODES) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            self.assertEqual(set(messages), {name for name, _ in DEFAULT_MODES})
            for msg in messages.values():
                self.assertAlmostEqual(max(p.x for p in msg.points), 1.0, places=6)
            for client in clients:
                self.assertTrue(client.wait_for_service(timeout_sec=5.0))
                future = client.call_async(GetParameters.Request(names=['use_sim_time']))
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
                self.assertTrue(future.result().values[0].bool_value)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):

    # Check clean process exits and remove the temporary URDF directory.
    def test_exit(self, proc_info, temporary):
        try:
            launch_testing.asserts.assertExitCodes(proc_info)
        finally:
            temporary.cleanup()
