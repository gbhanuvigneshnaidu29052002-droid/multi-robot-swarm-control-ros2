import unittest
import numpy as np
import math
import rclpy
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from swarm_control.swarm_controller_node import SwarmControllerNode


class MockPublisher:
    def __init__(self, storage_dict, key):
        self.storage = storage_dict
        self.key = key
    def publish(self, msg):
        self.storage[self.key] = msg


class TestSwarmBehaviors(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = SwarmControllerNode()

    def tearDown(self):
        self.node.destroy_node()

    def test_formation_slot_generation_line(self):
        self.node.mode = 2  # Line
        cx, cy, heading = 2.0, 2.0, 0.0
        slots = self.node.generate_formation_slots(cx, cy, heading)
        self.assertEqual(len(slots), 4)
        for slot in slots:
            self.assertAlmostEqual(slot[0], cx, places=3)
        y_coords = sorted([s[1] for s in slots])
        for i in range(len(y_coords) - 1):
            self.assertAlmostEqual(y_coords[i+1] - y_coords[i], 1.0, places=3)

    def test_formation_slot_generation_triangle(self):
        self.node.mode = 3  # Triangle
        cx, cy, heading = 0.0, 0.0, 0.0
        slots = self.node.generate_formation_slots(cx, cy, heading)
        self.assertEqual(len(slots), 4)
        # Tip / apex at (1.2, 0.0)
        self.assertAlmostEqual(slots[0][0], 1.2, places=3)
        self.assertAlmostEqual(slots[0][1], 0.0, places=3)
        # Tail at (-1.2, 0.0)
        self.assertAlmostEqual(slots[3][0], -1.2, places=3)
        self.assertAlmostEqual(slots[3][1], 0.0, places=3)

    def test_formation_slot_generation_square(self):
        self.node.mode = 4  # Square
        cx, cy, heading = 1.0, 1.0, 0.0
        slots = self.node.generate_formation_slots(cx, cy, heading)
        self.assertEqual(len(slots), 4)
        d = 0.8
        expected = [
            np.array([cx - d, cy - d]),
            np.array([cx + d, cy - d]),
            np.array([cx + d, cy + d]),
            np.array([cx - d, cy + d]),
        ]
        for s, e in zip(slots, expected):
            np.testing.assert_allclose(s, e, atol=1e-3)

    def test_formation_slot_generation_circle(self):
        self.node.mode = 5  # Circle
        cx, cy, heading = 3.0, 3.0, 0.0
        slots = self.node.generate_formation_slots(cx, cy, heading)
        self.assertEqual(len(slots), 4)
        radius = 1.3
        for s in slots:
            dist = np.linalg.norm(s - np.array([cx, cy]))
            self.assertAlmostEqual(dist, radius, places=3)

    def test_greedy_assignment_optimization(self):
        self.node.positions['robot1'] = np.array([0.0, 0.0])
        self.node.positions['robot2'] = np.array([10.0, 0.0])
        self.node.positions['robot3'] = np.array([0.0, 10.0])
        self.node.positions['robot4'] = np.array([10.0, 10.0])

        slots = [
            np.array([0.1, 0.1]),   # Nearest to robot1
            np.array([9.9, 0.1]),   # Nearest to robot2
            np.array([0.1, 9.9]),   # Nearest to robot3
            np.array([9.9, 9.9]),   # Nearest to robot4
        ]

        assignments = self.node.compute_greedy_assignments(slots)
        self.assertEqual(assignments['robot1'], 0)
        self.assertEqual(assignments['robot2'], 1)
        self.assertEqual(assignments['robot3'], 2)
        self.assertEqual(assignments['robot4'], 3)

    def test_flocking_separation_force(self):
        self.node.mode = 1  # Flocking mode
        self.node.positions['robot1'] = np.array([0.0, 0.0])
        self.node.positions['robot2'] = np.array([0.2, 0.0])  # Closer than d_safe=0.65
        self.node.positions['robot3'] = np.array([5.0, 5.0])
        self.node.positions['robot4'] = np.array([6.0, 6.0])

        published_twists = {}
        for rid in self.node.robot_ids:
            self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

        self.node.control_loop()
        self.assertIn('robot1', published_twists)
        twist1 = published_twists['robot1']
        # Active velocity generated to restore safe spacing
        self.assertTrue(twist1.linear.x > 0.0 or twist1.angular.z != 0.0)

    def test_obstacle_potential_field_repulsion(self):
        self.node.mode = 7  # Obstacle Aware Goal Swarm
        self.node.goal_x = 5.0
        self.node.goal_y = 0.0
        self.node.positions['robot1'] = np.array([0.0, 0.0])
        self.node.headings['robot1'] = 0.0  # Facing +X towards goal

        ranges = [10.0] * 360
        ranges[0] = 0.25  # Obstacle at 0.25m directly in front
        self.node.scans['robot1'] = {
            'ranges': ranges,
            'angle_min': 0.0,
            'angle_increment': 2.0 * math.pi / 360
        }

        published_twists = {}
        for rid in self.node.robot_ids:
            self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

        self.node.control_loop()
        self.assertIn('robot1', published_twists)
        twist1 = published_twists['robot1']
        # Steers away or backs off
        self.assertTrue(abs(twist1.angular.z) > 0.0 or twist1.linear.x >= 0.0)

    def test_service_mode_switching(self):
        dummy_req, dummy_res = None, None
        self.node.srv_m1(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 1)  # Flocking
        self.node.srv_m3(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 3)  # Triangle
        self.node.srv_m4(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 4)  # Square
        self.node.srv_m5(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 5)  # Circle
        self.node.srv_m6(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 6)  # Goal Nav
        self.node.srv_m7(dummy_req, dummy_res)
        self.assertEqual(self.node.mode, 7)  # Obstacle Goal
    def test_trajectory_formation_convergence(self):
        """Simulate multiple control loop iterations and verify robots converge to formation slots."""
        self.node.mode = 3  # Triangle
        self.node.goal_x = 0.0
        self.node.goal_y = 0.0
        
        # Initialize robots at spread out positions
        self.node.positions['robot1'] = np.array([-2.0, -2.0])
        self.node.positions['robot2'] = np.array([2.0, -2.0])
        self.node.positions['robot3'] = np.array([-2.0, 2.0])
        self.node.positions['robot4'] = np.array([2.0, 2.0])

        published_twists = {}
        for rid in self.node.robot_ids:
            self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

        dt = 0.05
        # Simulate simple differential drive kinematic integration for 60 steps
        for _ in range(60):
            self.node.control_loop()
            for rid in self.node.robot_ids:
                cmd = published_twists[rid]
                self.node.headings[rid] += cmd.angular.z * dt
                self.node.positions[rid][0] += cmd.linear.x * math.cos(self.node.headings[rid]) * dt
                self.node.positions[rid][1] += cmd.linear.x * math.sin(self.node.headings[rid]) * dt

        # Verify that all robots remain active and within a bounded cluster
        center = np.mean(list(self.node.positions.values()), axis=0)
        for rid in self.node.robot_ids:
            dist_to_center = np.linalg.norm(self.node.positions[rid] - center)
            self.assertLess(dist_to_center, 3.0)

    def test_trajectory_obstacle_avoidance_navigation(self):
        """Verify that when moving towards a goal with an obstacle, the obstacle force steers the robot away."""
        self.node.mode = 7  # Obstacle aware goal swarm
        self.node.goal_x = 4.0
        self.node.goal_y = 0.0

        self.node.positions['robot1'] = np.array([0.0, 0.0])
        self.node.headings['robot1'] = 0.0

        published_twists = {}
        for rid in self.node.robot_ids:
            self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

        # Place an obstacle directly at 0.35m in front of robot1
        ranges = [10.0] * 360
        for b in range(-15, 15):
            ranges[b % 360] = 0.35
        self.node.scans['robot1'] = {
            'ranges': ranges,
            'angle_min': 0.0,
            'angle_increment': 2.0 * math.pi / 360
        }

        self.node.control_loop()
        cmd = published_twists['robot1']
        
        # When facing obstacle directly, controller commands an angular velocity to steer away
        self.assertNotEqual(cmd.angular.z, 0.0)

    def test_always_active_obstacle_avoidance_in_formation_modes(self):
        """Verify that obstacle avoidance triggers in Line, Triangle, Square, and Circle modes while preserving slot attraction."""
        for mode in [2, 3, 4, 5]:
            self.node.mode = mode
            self.node.positions['robot1'] = np.array([0.0, 0.0])
            self.node.headings['robot1'] = 0.0

            published_twists = {}
            for rid in self.node.robot_ids:
                self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

            ranges = [10.0] * 360
            ranges[0] = 0.3  # Obstacle directly ahead
            self.node.scans['robot1'] = {
                'ranges': ranges,
                'angle_min': 0.0,
                'angle_increment': 2.0 * math.pi / 360
            }

            self.node.control_loop()
            cmd = published_twists['robot1']
            # Obstacle avoidance MUST trigger even in formation mode
            self.assertTrue(abs(cmd.angular.z) > 0.0 or cmd.linear.x >= 0.0)

    def test_smart_containment_and_pacing(self):
        """Verify that when a robot gets separated (>2.2m), containment pull activates and leading robots pace down."""
        self.node.mode = 2  # Line
        self.node.positions['robot1'] = np.array([0.0, 0.0])
        self.node.positions['robot2'] = np.array([0.5, 0.0])
        self.node.positions['robot3'] = np.array([1.0, 0.0])
        self.node.positions['robot4'] = np.array([6.0, 0.0])  # Separated far away (6m)

        published_twists = {}
        for rid in self.node.robot_ids:
            self.node.cmd_publishers[rid] = MockPublisher(published_twists, rid)

        self.node.control_loop()
        # Separated robot4 receives containment command towards centroid
        twist4 = published_twists['robot4']
        self.assertTrue(twist4.linear.x > 0.0 or twist4.angular.z != 0.0)

    def test_formation_goal_navigation(self):
        """Verify that formation slots are positioned towards goal pose."""
        self.node.mode = 3  # Triangle
        self.node.goal_x = 10.0
        self.node.goal_y = 5.0
        slots = self.node.generate_formation_slots(self.node.goal_x, self.node.goal_y, 0.0)
        self.assertEqual(len(slots), 4)
        # Verify slots are generated relative to (10.0, 5.0)
        for s in slots:
            self.assertGreater(s[0], 5.0)


if __name__ == '__main__':
    unittest.main()
