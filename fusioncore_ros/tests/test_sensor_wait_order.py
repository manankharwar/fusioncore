# The sensor wait must know which sensors to expect before any message arrives.
# Issue #137.
#
# on_activate used to subscribe first and fill the expected set last. The node spins
# on a MultiThreadedExecutor, so an IMU that was already streaming could be handled in
# between, compare an empty set against an empty set, and start the bias window with
# "All 0 configured sensors ready".
#
# The race needs the IMU to be publishing before the node activates, so this starts
# the stream first and then cycles activate/deactivate. One activation may miss the
# window, and that would make the test pass on the old code by luck.

import os
import threading
import time
import unittest

os.environ.setdefault('ROS_DOMAIN_ID', str(42 + os.getpid() % 40))

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

CYCLES = 10


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fusioncore_ros',
        executable='fusioncore_node',
        name='fusioncore',
        output='screen',
        parameters=[{
            'autostart': False,
            'init.wait_for_all_sensors': True,
            'init.sensor_wait_timeout': 60.0,
            'base_frame': 'base_link',
        }],
    )
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestSensorWaitOrder(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_sensor_wait_order')
        cls.client = cls.node.create_client(ChangeState, '/fusioncore/change_state')
        assert cls.client.wait_for_service(timeout_sec=30.0), 'lifecycle service never appeared'
        cls.imu_pub = cls.node.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        cls.streaming = True
        cls.stream = threading.Thread(target=cls._stream_imu, daemon=True)
        cls.stream.start()

    @classmethod
    def tearDownClass(cls):
        cls.streaming = False
        cls.stream.join(timeout=5.0)
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _stream_imu(cls):
        msg = Imu()
        msg.header.frame_id = 'base_link'
        msg.orientation.w = 1.0
        msg.linear_acceleration.z = 9.81
        while cls.streaming:
            msg.header.stamp = cls.node.get_clock().now().to_msg()
            cls.imu_pub.publish(msg)
            time.sleep(0.001)

    def _transition(self, transition_id):
        req = ChangeState.Request()
        req.transition.id = transition_id
        fut = self.client.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=30.0)
        assert fut.result() is not None and fut.result().success, \
            f'transition {transition_id} failed'

    def test_wait_never_completes_with_only_the_imu(self, proc_output):
        """Encoder and GNSS never publish, so the filter must keep waiting."""
        self._transition(Transition.TRANSITION_CONFIGURE)
        for _ in range(CYCLES):
            self._transition(Transition.TRANSITION_ACTIVATE)
            time.sleep(0.2)
            self._transition(Transition.TRANSITION_DEACTIVATE)

        # Proves the IMU stream reached the gate. Without it the check below would
        # also pass on a node that received nothing.
        proc_output.assertWaitFor('missing [Encoder, GNSS]', timeout=10)
        text = ''.join(out.text.decode() for out in proc_output)
        self.assertNotIn('configured sensors ready', text)
        self.assertNotIn('bias window before init', text)
