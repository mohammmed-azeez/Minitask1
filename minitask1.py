#!/usr/bin/env python3
"""
ROS2 node for controlling TurtleBot3 in a square pattern.
Part of COMP4034 Robotics Minitask 1.

This implementation uses both time-based control and odometry feedback
to move the robot in a precise square pattern.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
from enum import Enum
import time

class SquareState(Enum):
    """Define possible states for the square movement pattern"""
    INITIALIZING = 0
    MOVING = 1
    STOPPING = 2
    ROTATING = 3
    COMPLETED = 4

class RobotController(Node):
    """
    Controls TurtleBot3 movement in a square pattern.
    Uses both time-based control and odometry feedback.
    """
    
    def __init__(self):
        super().__init__('robot_controller')
        
        # Robot movement parameters
        self.linear_velocity = 0.2    # m/s
        self.angular_velocity = 0.5   # rad/s
        self.target_distance = 1.0    # meters per side
        self.stop_time = 0.5         # seconds to pause
        
        # Initialize controllers
        self.cmd_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_subscriber = self.create_subscription(
            Odometry,
            'odom',
            self.process_odometry,
            10
        )
        
        # State management
        self.current_state = SquareState.INITIALIZING
        self.start_time = None
        self.start_position = None
        self.current_position = None
        self.sides_completed = 0
        
        # Start the movement sequence
        self.movement_timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Robot controller initialized')

    def control_loop(self):
        """Main control loop for robot movement"""
        if self.current_state == SquareState.INITIALIZING:
            if self.current_position is not None:
                self.start_movement()
                
        elif self.current_state == SquareState.MOVING:
            if self.check_distance():
                self.prepare_for_rotation()
                
        elif self.current_state == SquareState.STOPPING:
            if time.time() - self.start_time >= self.stop_time:
                self.start_rotation()
                
        elif self.current_state == SquareState.ROTATING:
            if self.check_rotation():
                self.complete_movement()
                
        elif self.current_state == SquareState.COMPLETED:
            self.reset_sequence()

    def process_odometry(self, msg):
        """Process incoming odometry data"""
        self.current_position = msg.pose.pose.position
        if self.start_position is None:
            self.start_position = self.current_position

    def start_movement(self):
        """Begin forward movement"""
        self.send_velocity(self.linear_velocity, 0.0)
        self.current_state = SquareState.MOVING
        self.start_time = time.time()
        self.get_logger().info('Moving forward')

    def prepare_for_rotation(self):
        """Prepare robot for rotation"""
        self.send_velocity(0.0, 0.0)
        self.current_state = SquareState.STOPPING
        self.start_time = time.time()
        self.get_logger().info('Stopping before rotation')

    def start_rotation(self):
        """Begin rotation movement"""
        self.send_velocity(0.0, self.angular_velocity)
        self.current_state = SquareState.ROTATING
        self.start_time = time.time()
        self.get_logger().info('Rotating')

    def complete_movement(self):
        """Complete current movement sequence"""
        self.send_velocity(0.0, 0.0)
        self.sides_completed += 1
        
        if self.sides_completed >= 4:
            self.current_state = SquareState.COMPLETED
            self.get_logger().info('Square pattern completed')
        else:
            self.current_state = SquareState.STOPPING
            self.start_time = time.time()

    def reset_sequence(self):
        """Reset for next square pattern"""
        self.sides_completed = 0
        self.start_position = self.current_position
        self.current_state = SquareState.MOVING
        self.start_movement()

    def check_distance(self):
        """Check if target distance has been reached"""
        if self.start_position and self.current_position:
            dx = self.current_position.x - self.start_position.x
            dy = self.current_position.y - self.start_position.y
            distance = math.sqrt(dx * dx + dy * dy)
            return distance >= self.target_distance
        return False

    def check_rotation(self):
        """Check if rotation is complete"""
        rotation_time = math.pi / (2 * self.angular_velocity)
        return time.time() - self.start_time >= rotation_time

    def send_velocity(self, linear, angular):
        """Send velocity command to the robot"""
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_publisher.publish(msg)

def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        controller = RobotController()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        if 'controller' in locals():
            controller.send_velocity(0.0, 0.0)  # Ensure robot stops
            controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
