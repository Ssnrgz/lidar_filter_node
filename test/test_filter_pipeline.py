"""End-to-end checks: publish a known cloud, inspect the filtered output."""
import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

PITCH_DEG = 10.0


def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='lidar_filter_node', executable='lidar_filter_node',
            parameters=[{
                'enable_voxel_filter': False,
                'enable_sor_filter': False,
                'lidar_pitch_deg': PITCH_DEG,
            }]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFilterPipeline(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('filter_test')
        self.clouds, self.tfs = [], []
        self.pub = self.node.create_publisher(
            PointCloud2, '/velodyne_points', qos_profile_sensor_data)
        self.node.create_subscription(
            PointCloud2, '/velodyne_points_filtered', self.clouds.append,
            qos_profile_sensor_data)
        self.node.create_subscription(
            TFMessage, '/tf_static', lambda m: self.tfs.extend(m.transforms),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client = self.node.create_client(
            SetParameters, '/lidar_filter_node/set_parameters')
        self.assertTrue(self.client.wait_for_service(timeout_sec=15.0))

    def tearDown(self):
        self.node.destroy_node()

    def set_params(self, **values):
        request = SetParameters.Request(parameters=[
            Parameter(k, value=v).to_parameter_msg() for k, v in values.items()])
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        return all(r.successful for r in future.result().results)

    def run_filter(self, points):
        end = time.time() + 10.0
        self.clouds.clear()
        while not self.clouds and time.time() < end:
            self.pub.publish(point_cloud2.create_cloud_xyz32(
                Header(frame_id='velodyne'), points))
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.assertTrue(self.clouds, 'no filtered cloud received')
        cloud = self.clouds[-1]
        return cloud, [tuple(float(v) for v in p) for p in point_cloud2.read_points(
            cloud, field_names=('x', 'y', 'z'))]

    def test_range_and_height(self):
        self.assertTrue(self.set_params(
            enable_tilt_compensation=False, enable_height_filter=True))
        _, out = self.run_filter([
            (5.0, 0.0, 0.0),            # kept
            (0.1, 0.0, 0.0),            # closer than min_range
            (50.0, 0.0, 0.0),           # beyond max_range
            (5.0, 0.0, -0.8),           # ground
            (5.0, 0.0, 3.0),            # ceiling
            (float('nan'), 0.0, 0.0),
        ])
        self.assertEqual(out, [(5.0, 0.0, 0.0)])

    def test_invalid_parameter_rejected(self):
        self.assertFalse(self.set_params(voxel_leaf_size=-1.0))
        self.assertFalse(self.set_params(max_height=0.0))

    def test_tilt_restored_to_sensor_frame(self):
        self.assertTrue(self.set_params(
            enable_tilt_compensation=True, restore_sensor_frame=True))
        # At 10 deg nose-down, (5, 0, 0) is really below ground level and gets cut.
        cloud, out = self.run_filter([(2.0, 0.0, 0.0), (5.0, 0.0, 0.0)])
        self.assertEqual(len(out), 1)
        self.assertEqual(cloud.header.frame_id, 'velodyne')
        self.assertAlmostEqual(out[0][0], 2.0, places=3)
        self.assertAlmostEqual(out[0][2], 0.0, places=3)

    def test_leveled_cloud_has_own_frame_and_tf(self):
        self.assertTrue(self.set_params(
            enable_tilt_compensation=True, restore_sensor_frame=False,
            enable_height_filter=False))
        cloud, out = self.run_filter([(5.0, 0.0, 0.0)])
        self.assertEqual(cloud.header.frame_id, 'lidar_leveled')
        end = time.time() + 5.0
        while not self.tfs and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        tf = self.tfs[-1]
        self.assertEqual(
            (tf.header.frame_id, tf.child_frame_id), ('velodyne', 'lidar_leveled'))
        # Applying the TF (rotation about Y) must give back the sensor-frame point.
        angle = 2.0 * math.atan2(tf.transform.rotation.y, tf.transform.rotation.w)
        x, _, z = out[0]
        self.assertAlmostEqual(x * math.cos(angle) + z * math.sin(angle), 5.0, places=3)
        self.assertAlmostEqual(-x * math.sin(angle) + z * math.cos(angle), 0.0, places=3)
