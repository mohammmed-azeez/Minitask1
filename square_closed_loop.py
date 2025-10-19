#!/usr/bin/env python3
"""
Advanced TurtleBot path controller using closed-loop control with odometry feedback.
This module implements precise movement control using position and orientation feedback.
Date: October 2025
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
from enum import Enum

class NavigationState(Enum):
    """Defines the possible states for navigation control"""
    INITIALIZING = 0
    MOVING_TO_GOAL = 1
    ADJUSTING_HEADING = 2
    COMPLETING_TURN = 3
    WAITING = 4

class PrecisePathNavigator(Node):
    """
    Implements closed-loop control for precise robot movement.
    Uses odometry data to ensure accurate square path navigation.
    """
    
    def __init__(self):
        super().__init__('precise_path_navigator')
        
        # Navigation parameters
        self._target_side_length = 1.0  # meters
        self._max_linear_speed = 0.2    # m/s
        self._max_angular_speed = 0.5   # rad/s
        self._position_tolerance = 0.05  # meters
        self._angle_tolerance = 0.05     # radians
        
        # Control parameters
        self._linear_p_gain = 0.5      # Proportional gain for linear velocity
        self._angular_p_gain = 1.0     # Proportional gain for angular velocity
        
        # Navigation state tracking
        self._nav_state = NavigationState.INITIALIZING
        self._corners_completed = 0
        self._start_position = None
        self._current_goal = None
        self._target_heading = 0.0
        
        # Set up publishers and subscribers
        self._cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self._process_odometry,
            10
        )
        
        self.get_logger().info('Precise path navigator initialized')
        
    def _process_odometry(self, msg):
        """
        Processes incoming odometry data and updates navigation control.
        Args:
            msg: Odometry message containing position and orientation data
        """
        current_pos = msg.pose.pose.position
        current_orientation = msg.pose.pose.orientation
        
        # Initialize starting position
        if self._nav_state == NavigationState.INITIALIZING:
            self._start_position = current_pos
            self._current_goal = self._calculate_next_goal(current_pos, 0)
            self._nav_state = NavigationState.MOVING_TO_GOAL
            return
            
        # Get current heading from quaternion
        current_heading = self._get_yaw_from_quaternion(current_orientation)
        
        # State machine for navigation
        if self._nav_state == NavigationState.MOVING_TO_GOAL:
            self._handle_forward_movement(current_pos, current_heading)
        elif self._nav_state == NavigationState.ADJUSTING_HEADING:
            self._handle_rotation(current_heading)
            
    def _handle_forward_movement(self, current_pos, current_heading):
        """
        Controls forward movement towards the current goal
        Args:
            current_pos: Current position from odometry
            current_heading: Current heading angle in radians
        """
        distance_to_goal = self._calculate_distance(current_pos, self._current_goal)
        
        if distance_to_goal < self._position_tolerance:
            # Reached the goal point, prepare to turn
            self._stop_movement()
            self._target_heading = self._normalize_angle(current_heading + math.pi/2)
            self._nav_state = NavigationState.ADJUSTING_HEADING
            return
            
        # Calculate required heading to goal
        heading_to_goal = math.atan2(
            self._current_goal.y - current_pos.y,
            self._current_goal.x - current_pos.x
        )
        
        # Calculate velocities using proportional control
        heading_error = self._normalize_angle(heading_to_goal - current_heading)
        linear_vel = self._max_linear_speed * (1 - abs(heading_error))
        angular_vel = self._angular_p_gain * heading_error
        
        self._send_velocity_command(linear_vel, angular_vel)
        
    def _handle_rotation(self, current_heading):
        """
        Controls rotation to achieve target heading
        Args:
            current_heading: Current heading angle in radians
        """
        angle_error = self._normalize_angle(self._target_heading - current_heading)
        
        if abs(angle_error) < self._angle_tolerance:
            # Completed the turn
            self._stop_movement()
            self._corners_completed += 1
            
            if self._corners_completed >= 4:
                self._corners_completed = 0
                self.get_logger().info('Square pattern completed')
                
            # Calculate next goal position
            current_pos = self._get_current_position()
            self._current_goal = self._calculate_next_goal(current_pos, current_heading)
            self._nav_state = NavigationState.MOVING_TO_GOAL
            return
            
        # Apply proportional control for rotation
        angular_vel = self._angular_p_gain * angle_error
        self._send_velocity_command(0.0, angular_vel)
        
    def _calculate_next_goal(self, current_pos, heading):
        """
        Calculates the next goal position based on current position and heading
        Args:
            current_pos: Current position
            heading: Current heading angle in radians
        Returns:
            Next goal position
        """
        goal = type(current_pos)()  # Create same type as current_pos
        goal.x = current_pos.x + self._target_side_length * math.cos(heading)
        goal.y = current_pos.y + self._target_side_length * math.sin(heading)
        goal.z = current_pos.z
        return goal
        
    def _get_yaw_from_quaternion(self, q):
        """
        Extracts yaw angle from quaternion
        Args:
            q: Quaternion message
        Returns:
            Yaw angle in radians
        """
        # Convert quaternion to Euler angles (yaw)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)
        
    def _normalize_angle(self, angle):
        """
        Normalizes angle to [-π, π] range
        Args:
            angle: Angle in radians
        Returns:
            Normalized angle in radians
        """
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
        
    def _calculate_distance(self, pos1, pos2):
        """
        Calculates Euclidean distance between two positions
        Args:
            pos1: First position
            pos2: Second position
        Returns:
            Distance in meters
        """
        return math.sqrt(
            (pos2.x - pos1.x) ** 2 +
            (pos2.y - pos1.y) ** 2
        )
        
    def _send_velocity_command(self, linear_vel, angular_vel):
        """
        Sends velocity command to the robot
        Args:
            linear_vel: Linear velocity in m/s
            angular_vel: Angular velocity in rad/s
        """
        cmd = Twist()
        cmd.linear.x = float(linear_vel)
        cmd.angular.z = float(angular_vel)
        self._cmd_vel_pub.publish(cmd)
        
    def _stop_movement(self):
        """Stops all robot movement"""
        self._send_velocity_command(0.0, 0.0)
        
    def _get_current_position(self):
        """Gets the current position (placeholder for actual implementation)"""
        return self._start_position  # In real implementation, this would return actual position

def main(args=None):
    """Main function to initialize and run the node"""
    rclpy.init(args=args)
    
    try:
        navigator = PrecisePathNavigator()
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    finally:
        # Clean shutdown
        if 'navigator' in locals():
            navigator._stop_movement()
            navigator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()