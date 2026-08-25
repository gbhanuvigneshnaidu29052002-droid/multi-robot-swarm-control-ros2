#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from std_srvs.srv import Empty
import math
import numpy as np

class SwarmControllerNode(Node):
    def __init__(self):
        super().__init__('swarm_controller_node')
        
        self.robot_ids = ['robot1', 'robot2', 'robot3', 'robot4']
        self.num_robots = len(self.robot_ids)
        
        # Operational parameters: Mode 2 is default (Line Formation)
        self.mode = 2  
        self.goal_x = 4.5
        self.goal_y = 4.5
        
        # Potential Field Weight Configurations
        self.w_separation = 1.8
        self.w_alignment = 0.5
        self.w_cohesion = 1.0
        self.w_goal = 2.0
        self.w_obstacle = 2.5
        
        # Operational Distance Thresholds
        self.d_safe = 0.65       # Separation distance threshold
        self.d_swarm = 4.0       # Local swarm interaction radius
        self.d_obs_thresh = 0.55 # LiDAR trigger proximity
        
        # Fleet State Tracking Data structures
        self.positions = {rid: np.array([0.0, 0.0]) for rid in self.robot_ids}
        self.headings = {rid: 0.0 for rid in self.robot_ids}
        self.velocities = {rid: np.array([0.0, 0.0]) for rid in self.robot_ids}
        self.scans = {rid: {'ranges': [], 'angle_min': 0.0, 'angle_increment': 0.0} for rid in self.robot_ids}
        
        # Map out publishers for each independent robot namespace
        self.cmd_publishers = {
            rid: self.create_publisher(Twist, f'/{rid}/cmd_vel', 10) for rid in self.robot_ids
        }
        self.marker_pub = self.create_publisher(MarkerArray, '/swarm_visualizations', 10)
        
        # Dynamic subscriptions setup
        self.odom_subs = {}
        self.scan_subs = {}
        for rid in self.robot_ids:
            self.odom_subs[rid] = self.create_subscription(
                Odometry, f'/{rid}/odom', lambda msg, r=rid: self.odom_callback(msg, r), 10
            )
            self.scan_subs[rid] = self.create_subscription(
                LaserScan, f'/{rid}/scan', lambda msg, r=rid: self.scan_callback(msg, r), 10
            )
            
        # Global target subscriber stream hook
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.global_goal_callback, 10
        )
        
        # Generate operational runtime service mappings
        self.create_service(Empty, '/mode_flocking', self.srv_m1)
        self.create_service(Empty, '/mode_line', self.srv_m2)
        self.create_service(Empty, '/mode_triangle', self.srv_m3)
        self.create_service(Empty, '/mode_square', self.srv_m4)
        self.create_service(Empty, '/mode_circle', self.srv_m5)
        self.create_service(Empty, '/mode_goal_nav', self.srv_m6)
        self.create_service(Empty, '/mode_obstacle_goal', self.srv_m7)
        
        # Synchronous Core Pipeline Thread (Run at 20Hz)
        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Swarm Processing Optimization Engine Active. Default Mode: Line (2)")

    # Odometry state updates parse
    def odom_callback(self, msg, robot_id):
        pos = msg.pose.pose.position
        self.positions[robot_id] = np.array([pos.x, pos.y])
        
        # Parse quaternion orientation directly to yaw angles
        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.headings[robot_id] = math.atan2(siny_cosp, cosy_cosp)
        
        linear_v = msg.twist.twist.linear.x
        self.velocities[robot_id] = np.array([
            linear_v * math.cos(self.headings[robot_id]),
            linear_v * math.sin(self.headings[robot_id])
        ])

    def scan_callback(self, msg, robot_id):
        self.scans[robot_id] = {
            'ranges': list(msg.ranges),
            'angle_min': msg.angle_min,
            'angle_increment': msg.angle_increment
        }

    def global_goal_callback(self, msg):
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self.get_logger().info(f"Target Destination Coordinates updated to: ({self.goal_x:.2f}, {self.goal_y:.2f})")

    # Service bindings to modify operational profiles
    def srv_m1(self, r, s): self.mode = 1; self.get_logger().info("Switched: Flocking (1)"); return s
    def srv_m2(self, r, s): self.mode = 2; self.get_logger().info("Switched: Line Formation (2)"); return s
    def srv_m3(self, r, s): self.mode = 3; self.get_logger().info("Switched: Triangle Formation (3)"); return s
    def srv_m4(self, r, s): self.mode = 4; self.get_logger().info("Switched: Square Formation (4)"); return s
    def srv_m5(self, r, s): self.mode = 5; self.get_logger().info("Switched: Circle Formation (5)"); return s
    def srv_m6(self, r, s): self.mode = 6; self.get_logger().info("Switched: Goal Swarm Tracking (6)"); return s
    def srv_m7(self, r, s): self.mode = 7; self.get_logger().info("Switched: Obstacle Aware Goal Swarm (7)"); return s

    # Proximity Matrix Optimization Tracker
    def compute_greedy_assignments(self, slots):
        available_robots = list(self.robot_ids)
        assignments = {}
        for slot_idx, slot_pos in enumerate(slots):
            if not available_robots: break
            distances = [np.linalg.norm(self.positions[rid] - slot_pos) for rid in available_robots]
            best_idx = np.argmin(distances)
            chosen_robot = available_robots.pop(best_idx)
            assignments[chosen_robot] = slot_idx
        return assignments

    # Math geometric vertices generator engine
    def generate_formation_slots(self, cx, cy, heading):
        slots = []
        if self.mode == 2:   # Line Formation
            spacing = 1.0
            for i in range(self.num_robots):
                offset = (i - (self.num_robots - 1) / 2.0) * spacing
                slots.append(np.array([cx - offset * math.sin(heading), cy + offset * math.cos(heading)]))
        elif self.mode == 3: # Triangle Formation
            slots.append(np.array([cx + 1.2 * math.cos(heading), cy + 1.2 * math.sin(heading)]))
            slots.append(np.array([cx - 0.6 * math.cos(heading) - 0.9 * math.sin(heading), cy - 0.6 * math.sin(heading) + 0.9 * math.cos(heading)]))
            slots.append(np.array([cx - 0.6 * math.cos(heading) + 0.9 * math.sin(heading), cy - 0.6 * math.sin(heading) - 0.9 * math.cos(heading)]))
            slots.append(np.array([cx - 1.2 * math.cos(heading), cy - 1.2 * math.sin(heading)]))
        elif self.mode == 4: # Square Formation (Rotated dynamically with heading)
            d = 0.8
            local_corners = [(-d, -d), (d, -d), (d, d), (-d, d)]
            for dx, dy in local_corners:
                rot_x = cx + dx * math.cos(heading) - dy * math.sin(heading)
                rot_y = cy + dx * math.sin(heading) + dy * math.cos(heading)
                slots.append(np.array([rot_x, rot_y]))
        elif self.mode == 5: # Circle Formation
            radius = 1.3
            for i in range(self.num_robots):
                angle = heading + i * (2.0 * math.pi / self.num_robots)
                slots.append(np.array([cx + radius * math.cos(angle), cy + radius * math.sin(angle)]))
        else:
            for _ in range(self.num_robots):
                slots.append(np.array([cx, cy]))
        return slots

    # Main synchronous velocity vector generation runtime loop
    def control_loop(self):
        all_pos = np.array(list(self.positions.values()))
        if len(all_pos) == 0: return
        swarm_center = np.mean(all_pos, axis=0)
        
        vec_to_goal = np.array([self.goal_x, self.goal_y]) - swarm_center
        formation_heading = math.atan2(vec_to_goal[1], vec_to_goal[0]) if np.linalg.norm(vec_to_goal) > 0.1 else 0.0
        
        target_reference = np.array([self.goal_x, self.goal_y])
        
        # Smart Swarm Dispersion Monitoring & Adaptive Pacing Engine
        dists_to_center = [np.linalg.norm(self.positions[rid] - swarm_center) for rid in self.robot_ids]
        max_dist_to_center = max(dists_to_center) if dists_to_center else 0.0
        
        # Adaptive Pacing: If any straggler is > 2.0m from centroid, scale down speed of leading robots
        pacing_factor = 1.0
        if max_dist_to_center > 2.0:
            pacing_factor = max(0.25, 1.0 - (max_dist_to_center - 2.0) / 2.0)
        
        if self.mode in [2, 3, 4, 5, 6, 7]:
            slots = self.generate_formation_slots(target_reference[0], target_reference[1], formation_heading)
            assignments = self.compute_greedy_assignments(slots)
        else:
            slots = [swarm_center for _ in range(self.num_robots)]
            assignments = {rid: idx for idx, rid in enumerate(self.robot_ids)}

        for rid in self.robot_ids:
            p_i = self.positions[rid]
            heading_i = self.headings[rid]
            dist_to_center = np.linalg.norm(p_i - swarm_center)
            
            # 1. Compute Reynolds Swarm Potentials
            v_sep, v_alg, v_coh = np.array([0.0, 0.0]), np.array([0.0, 0.0]), np.array([0.0, 0.0])
            neighbors = 0
            
            for other_id in self.robot_ids:
                if other_id == rid: continue
                p_j = self.positions[other_id]
                dist = np.linalg.norm(p_i - p_j)
                
                if dist < self.d_swarm:
                    neighbors += 1
                    if dist < self.d_safe and dist > 0.001:
                        v_sep += (p_i - p_j) / (dist ** 2)
                    v_alg += self.velocities[other_id]
                    v_coh += p_j

            if neighbors > 0:
                v_alg /= neighbors
                v_coh = (v_coh / neighbors) - p_i
                
            # 2. Compute Target Vectors
            v_goal = np.array([0.0, 0.0])
            if self.mode in [2, 3, 4, 5, 7]:
                v_goal = slots[assignments[rid]] - p_i
                if np.linalg.norm(v_goal) > 0.001:
                    v_goal /= np.linalg.norm(v_goal)
            elif self.mode == 6:
                v_goal = np.array([self.goal_x, self.goal_y]) - p_i
                if np.linalg.norm(v_goal) > 0.001:
                    v_goal /= np.linalg.norm(v_goal)

            # 3. Compute Reactive Obstacle Potential field vectors via LiDAR readings (Always Active)
            v_obs = np.array([0.0, 0.0])
            if rid in self.scans and len(self.scans[rid]['ranges']) > 0:
                scan_info = self.scans[rid]
                scan_data = scan_info['ranges']
                angle_min = scan_info['angle_min']
                angle_inc = scan_info['angle_increment'] if scan_info['angle_increment'] > 0 else (2.0 * math.pi / max(1, len(scan_data)))
                
                obs_count = 0
                for idx, r in enumerate(scan_data):
                    if math.isnan(r) or math.isinf(r) or r <= 0.0: continue
                    if r < self.d_obs_thresh:
                        angle = heading_i + angle_min + (idx * angle_inc)
                        mag = (1.0 / r - 1.0 / self.d_obs_thresh) / (r ** 2)
                        v_obs += np.array([-math.cos(angle), -math.sin(angle)]) * mag
                        obs_count += 1
                
                if obs_count > 0:
                    v_obs /= max(1.0, obs_count / 8.0)
                norm_obs = np.linalg.norm(v_obs)
                if norm_obs > 2.0:
                    v_obs = (v_obs / norm_obs) * 2.0

            # 4. Containment Pull Vector for Separated / Straggling Robots
            v_contain = np.array([0.0, 0.0])
            w_contain = 0.0
            if dist_to_center > 2.2:
                v_contain = swarm_center - p_i
                if np.linalg.norm(v_contain) > 0.001:
                    v_contain /= np.linalg.norm(v_contain)
                w_contain = 3.0

            # Apply runtime balancing parameters profiles weights
            w_s = self.w_separation if self.mode != 1 else 2.5
            w_a = self.w_alignment if self.mode == 1 else 0.2
            w_c = (self.w_cohesion + 1.5) if dist_to_center > 2.0 else (self.w_cohesion if self.mode == 1 else 0.1)
            w_g = self.w_goal if self.mode in [2, 3, 4, 5, 6, 7] else 0.0
            w_o = self.w_obstacle  # Always active in ALL operational profiles
            
            v_total = (w_s * v_sep) + (w_a * v_alg) + (w_c * v_coh) + (w_g * v_goal) + (w_o * v_obs) + (w_contain * v_contain)
            
            # Map down control potentials vector to specific twist fields formats
            twist = Twist()
            norm_v = np.linalg.norm(v_total)
            
            if norm_v > 0.04:
                desired_yaw = math.atan2(v_total[1], v_total[0])
                yaw_error = math.atan2(math.sin(desired_yaw - heading_i), math.cos(desired_yaw - heading_i))
                
                if abs(yaw_error) > 0.65:
                    twist.linear.x = 0.02
                    twist.angular.z = 1.0 * np.sign(yaw_error)
                else:
                    if dist_to_center <= 2.0:
                        twist.linear.x = min(0.16, 0.4 * norm_v * math.cos(yaw_error)) * pacing_factor
                    else:
                        twist.linear.x = min(0.18, 0.4 * norm_v * math.cos(yaw_error))
                    twist.angular.z = 1.3 * yaw_error
            else:
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                
            self.cmd_publishers[rid].publish(twist)

        self.publish_visuals(swarm_center, slots, assignments)

    # Telemetry rendering updates for display tracking inside Rviz
    def publish_visuals(self, center, slots, assignments):
        array = MarkerArray()
        now = self.get_clock().now().to_msg()
        
        # Explicitly construct an authorized Header submessage (stamp 0 tells RViz to always render at latest transform)
        msg_header = Header()
        msg_header.frame_id = 'map'
        msg_header.stamp.sec = 0
        msg_header.stamp.nanosec = 0
        
        # Center tracking node configuration
        mc = Marker(header=msg_header, ns='metrics', id=0, type=Marker.SPHERE, action=Marker.ADD)
        mc.pose.position.x, mc.pose.position.y, mc.pose.position.z = float(center[0]), float(center[1]), 0.25
        mc.scale.x, mc.scale.y, mc.scale.z = 0.25, 0.25, 0.25
        mc.color.r, mc.color.g, mc.color.b, mc.color.a = 1.0, 1.0, 0.0, 0.9
        array.markers.append(mc)

        # Global destination node representation
        mg = Marker(header=msg_header, ns='metrics', id=1, type=Marker.CYLINDER, action=Marker.ADD)
        mg.pose.position.x, mg.pose.position.y, mg.pose.position.z = float(self.goal_x), float(self.goal_y), 0.15
        mg.scale.x, mg.scale.y, mg.scale.z = 0.2, 0.2, 0.3
        mg.color.r, mg.color.g, mg.color.b, mg.color.a = 0.0, 0.0, 1.0, 0.8
        array.markers.append(mg)

        # Render shape slot geometries
        for idx, slot in enumerate(slots):
            ms = Marker(header=msg_header, ns='slots', id=idx, type=Marker.CUBE, action=Marker.ADD)
            ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = float(slot[0]), float(slot[1]), 0.05
            ms.scale.x, ms.scale.y, ms.scale.z = 0.12, 0.12, 0.12
            ms.color.r, ms.color.g, ms.color.b, ms.color.a = 0.0, 1.0, 0.0, 0.7
            array.markers.append(ms)

        # Assign robot 3D bodies, heading arrows, tags and connector strips
        for idx, rid in enumerate(self.robot_ids):
            rx, ry = float(self.positions[rid][0]), float(self.positions[rid][1])
            heading = float(self.headings[rid])

            # Robot 3D Body disc
            mb = Marker(header=msg_header, ns='robots', id=idx, type=Marker.CYLINDER, action=Marker.ADD)
            mb.pose.position.x, mb.pose.position.y, mb.pose.position.z = rx, ry, 0.08
            mb.scale.x, mb.scale.y, mb.scale.z = 0.28, 0.28, 0.12
            mb.color.r, mb.color.g, mb.color.b, mb.color.a = 0.1, 0.7, 0.9, 0.95
            array.markers.append(mb)

            # Robot heading orientation arrow
            ma = Marker(header=msg_header, ns='headings', id=idx, type=Marker.ARROW, action=Marker.ADD)
            ma.pose.position.x, ma.pose.position.y, ma.pose.position.z = rx, ry, 0.14
            # Quaternion for 2D yaw rotation
            ma.pose.orientation.z = math.sin(heading / 2.0)
            ma.pose.orientation.w = math.cos(heading / 2.0)
            ma.scale.x, ma.scale.y, ma.scale.z = 0.35, 0.06, 0.06
            ma.color.r, ma.color.g, ma.color.b, ma.color.a = 1.0, 0.3, 0.1, 1.0
            array.markers.append(ma)

            # Text ID label above robot
            mt = Marker(header=msg_header, ns='labels', id=idx, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            mt.pose.position.x, mt.pose.position.y, mt.pose.position.z = rx, ry, 0.35
            mt.scale.x, mt.scale.y, mt.scale.z = 0.2, 0.2, 0.2
            mt.text = f"ID:{rid[-1]}"
            mt.color.r, mt.color.g, mt.color.b, mt.color.a = 1.0, 1.0, 1.0, 1.0
            array.markers.append(mt)

            if self.mode in [2, 3, 4, 5, 7]:
                ml = Marker(header=msg_header, ns='lines', id=idx, type=Marker.LINE_STRIP, action=Marker.ADD)
                ml.scale.x = 0.02
                ml.color.r, ml.color.g, ml.color.b, ml.color.a = 1.0, 0.5, 0.0, 0.6
                ml.points.append(Point(x=rx, y=ry, z=0.02))
                ml.points.append(Point(x=float(slots[assignments[rid]][0]), y=float(slots[assignments[rid]][1]), z=0.02))
                array.markers.append(ml)

        self.marker_pub.publish(array)

def main(args=None):
    rclpy.init(args=args)
    node = SwarmControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
