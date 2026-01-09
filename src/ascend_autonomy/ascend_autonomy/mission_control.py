import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped, Twist, Point
from std_msgs.msg import String, Float32MultiArray
from mavros_msgs.msg import State as MavState
from mavros_msgs.srv import CommandBool, SetMode

import numpy as np
import math
import time
import os

class State:
    INIT = 0                # Waiting for Offboard
    TAKEOFF = 1             # Climbing to 3m
    SEARCH_PATTERN = 2      # Executing lawnmowing
    VISUAL_SERVO = 3        # PID Centering on Rock
    LOG_DATA = 4            # Hovering and Saving Coordinates
    RETURN_HOME = 5         # Flying back to (0,0)
    PRECISION_LAND = 6      # Visual Homing on Base Station
    LANDED = 7              # Mission Complete
    EMERGENCY = 99          # Failsafe

class MissionControl(Node):
    def __init__(self):
        super().__init__('mission_control')

        # --- CONFIGURATION PARAMETERS ---
        self.target_alt = 3.0
        self.search_spd = 0.5
        self.servo_gain_p = 0.4
        self.acceptance_rd = 0.2
        self.arena_dims = (12.0, 9.0)       # Assuming last year's map

        self.current_state = State.INIT
        self.current_pose = PoseStamped()
        self.mav_state = MavState()

        self.waypoints = []
        self.wp_index = 0
        self.target_feature_loc = None
        self.mission_start_time = time.time()

        # --- LOGGING ---
        self.log_path = os.path.expanduser('~/mission_logs.txt')
        with open(self.log_path, 'w') as f:
            f.write("Timestamp, Event, X, Y, Z\n")


        # QOS Config for high-rate camera data
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # TODO:
        # Subscriptions: Pose, State, YOLO output
        # Publishers: Pose, Velocity
        # Service: Arming, Mode
        # Control Loop Timing and Loop definitions
        # State Transition Logic

        # --- SUBS ---
        # Local Position (Output from VIO/EKF)
        self.pose_sub = self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self.pose_cb, 10
        )

        # MAVROS State
        self.state_sub = self.create_subscription(
            MavState, '/mavros/state', self.state_cb, 10
        )

        # Perception Mode (YOLO Output)
        # format: [class_id, confidence, center_u, center_v, width, height]
        self.vision_sub = self.create_subscription(
            Float32MultiArray, '/perception/target_data', self.vision_cb, qos_sensor
        )

        # --- PUBS ---
        # Positon Target (Waypoint)
        self.pos_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10
        )
        # Velocity Target (Visual Servoing)
        self.vel_pub = self.create_publisher(
            Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 10
        )

        # SERVICE CLIENT
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(CommandBool, '/mavros/set_mode')

        # MAIN CONTROL LOOP
        self.timer = self.create_timer(0.05, self.control_loop)
        
        self.generate_lawnmower_path()
        self.get_logger().info("ASCEND Mission Control")

    
    def pose_cb(self, msg):
        self.current_pose = msg
    
    def state_cb(self, msg):
        self.current_state = msg

    def vision_cb(self, msg):
        if len(msg.data) < 4: return

        confidence = msg.data[1]
        if confidence > 0.8 and self.current_state == State.SEARCH_PATTERN:
            self.get_logger().info("Target Sighted. Starting Visual Servo.")
            self.target_feature_loc = [msg.data[2], msg.data[3]]
            self.current_state = State.VISUAL_SERVO

        elif self.current_state == State.VISUAL_SERVO:
            self.target_feature_loc = [msg.data[2], msg.data[3]]
    
    # TODO : INIT, TAKEOFF, SEARCH_PATTERN, VISUAL_SERVO, LOG_DATA, RETURN_HOME, PRECISION_LAND
    # LANDED, EMERGENCY
    
    # States : 
    # INIT -> TAKEOFF
    # TAKEOFF -> Reach Height -> SEARCH_PATTERN
    # SEARCH_PATTERN -> vision callback -> VISUAL_SERVO
    # VISUAL_SERVO -> Centered on the feature -> LOG_DATA
    # LOG_DATA -> SEARCH_PATTERN
    # SEARCH_PATTERN -> Completed Lawnmower -> RETURN_HOME
    # RETURN_HOME -> Once on base station -> PRECISION_LAND
    # PRECISION_LAND -> LANDED
    # Any State -> Out of Bounds -> EMERGENCY

    # CONTROL LOGIC
    def control_loop(self):
        if self.current_pose.pose.position.z > 6.5 or \
        abs(self.current_pose.pose.position.x) > 13.0 :
            self.get_logger().info("Out of Bounds. Emergency Mode!")
            self.current_state = State.EMERGENCY

        if self.current_state == State.INIT:
            if self.mav_state.mode == 'OFFBOARD' and self.mav_state.armed:
                self.get_logger().info("Taking Off...")
                self.current_state = State.TAKEOFF
            else:
                self.publish_position(0.0, 0.0, 0.0)
        
        elif self.current_state == State.TAKEOFF:
            self.publish_position(0.0, 0.0, self.target_alt)
            if self.has_reached_waypoint(0.0, 0.0, self.target_alt):
                self.get_logger().info("3m altitude Reached. Starting Search.")
                self.current_state = State.SEARCH_PATTERN
        
        elif self.current_state == State.SEARCH_PATTERN:
            if self.wp_index < len(self.waypoints):
                target = self.waypoints[self.wp_index]
                self.publish_position(target[0], target[1], self.target_alt)

                if self.has_reached_waypoint(target[0], target[1], self.target_alt):
                    self.wp_index += 1
            else:
                self.get_logger().info("Search Pattern Complete. Returning Home.")
                self.current_state = State.RETURN_HOME

        elif self.current_state == State.VISUAL_SERVO:
            if self.target_feature_loc:
                self.perform_visual_servo()
            else:
                self.publish_velocity(0.0, 0.0, 0.0)
        
        elif self.current_state == State.LOG_DATA:
            self.publish_position(
                self.current_pose.pose.position.x,
                self.current_pose.pose.position.y,
                self.target_alt
            )
            self.log_feature_coordinates()
            self.current_state == State.SEARCH_PATTERN

        elif self.current_state == State.RETURN_HOME:
            self.publish_position(0.0, 0.0, self.target_alt)
            if self.has_reached_waypoint(0.0, 0.0, self.target_alt):
                self.current_state = State.PRECISION_LAND

        elif self.current_state == State.PRECISION_LAND:
            # Using MAVROS auto-land for now
            self.set_mode_client.call_async(SetMode.Request(custom_mode='AUTO.LAND'))
            self.current_state = State.LANDED

        elif self.current_state == State.EMERGENCY:
            self.set_mode_client.call_async(SetMode.Request(custom_mode='AUTO.LAND'))

    # TODO
    # generate_lawnmower_path()
    # publish_position()
    # publish_velocity()
    # has_reached_waypoint()
    # perform_visual_servo()
    # log_feature_coordinates()

    # --- Helper Functions ---
    def generate_lawnmower_path(self):
        self.waypoints = [
            (0.0, 1.8), (11.0, 1.8),
            (11.0, 5.4), (0.0, 5.4),
            (0.0, 8.0), (11.0, 8.0)
        ]

    def publish_position(self, x, y, z):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        self.pos_pub.publish(msg)
    
    def publish_velocity(self, x, y, z):
        msg = Twist()
        msg.linear.x = float(x)
        msg.linear.y = float(y)
        msg.linear.z = float(z)
        self.vel_pub.publish(msg)

    def has_reached_waypoint(self, x, y, z):
        curr = self.current_pose.pose.position
        dist = math.sqrt((curr.x - x)**2 + (curr.y - y)**2 + (curr.z - z)**2)
        return dist < self.acceptance_rd

    def perform_visual_servo(self):
        cx, cy = 320, 240 # Assumption 640 x 480 camera
        u, v = self.target_feature_loc

        err_x = cx - u
        err_y = cy - v
        if abs(err_x) < 20 and abs(err_y) < 20:
            self.get_logger().info("Target Locked. Logging...")
            self.publish_velocity(0.0, 0.0, 0.0)
            self.current_state = State.LOG_DATA
            return

        # TOO LAZY ... YOU GET ONLY P-Controller for now
        vel_x = self.servo_gain_p * (err_y / cy)
        vel_y = self.servo_gain_p * -(err_x / cx)
        self.publish_velocity(vel_x, vel_y, 0.0)

    def log_feature_coordinates(self):
        x = self.current_pose.pose.position.x
        y = self.current_pose.pose.position.y
        z = self.current_pose.pose.position.z

        log_entry = f"{time.time()}, FEATURE_DETECTED, {x:.3f}, {y:.3f}, {z:.3f}\n"
        with open(self.log_path, 'a') as f:
            f.write(log_entry)
        self.get_logger().info(f"Logged feature at : {x}, {y}")
        time.sleep(1.0)

def main(args=None):
    rclpy.init(args=args)
    node = MissionControl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()