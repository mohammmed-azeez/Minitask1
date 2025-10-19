#!/usr/bin/env python3
"""
Basic TurtleBot path controller using open-loop control.
This module implements a simple time-based approach to move the robot in a square pattern.
Date: October 2025
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time
from enum import Enum

class RobotAction(Enum):
    """Defines possible robot movement actions"""
    IDLE = 0
    MOVE_STRAIGHT = 1
    ROTATE = 2
    PAUSE = 3

class PathController(Node):
    """
    Controls robot movement using time-based commands.
    Implements basic open-loop control for square path navigation.
    """
    
    def __init__(self):
        super().__init__('path_controller')
        
        # Robot movement configuration
        self._linear_velocity = 0.2     # Speed when moving straight (m/s)
        self._angular_velocity = 0.5    # Speed when turning (rad/s)
        self._side_length = 1.0        # Length of square side (meters)
        self._pause_duration = 0.5     # Pause between movements (seconds)
        
        # Calculate timings
        self._forward_time = self._side_length / self._linear_velocity
        self._rotation_time = 1.57079633 / self._angular_velocity  # π/2 radians (90 degrees)
        
        # Initialize control variables
        self._current_action = RobotAction.IDLE
        self._action_start_time = 0.0
        self._sides_completed = 0
        
        # Create velocity command publisher
        self._cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Set up control loop
        self._control_timer = self.create_timer(0.1, self._control_loop)
        self.get_logger().info('Path controller initialized')
        
    def _control_loop(self):
        """
        Main control loop that manages robot movement sequence.
        Handles transitions between different movement states.
        """
        current_time = time.time()
        
        if self._current_action == RobotAction.IDLE:
            # Start the square movement pattern
            self._start_forward_movement()
            
        elif self._current_action == RobotAction.MOVE_STRAIGHT:
            if current_time - self._action_start_time >= self._forward_time:
                self._prepare_for_rotation()
            else:
                self._move_forward()
                
        elif self._current_action == RobotAction.ROTATE:
            if current_time - self._action_start_time >= self._rotation_time:
                self._complete_rotation()
            else:
                self._rotate()
                
        elif self._current_action == RobotAction.PAUSE:
            if current_time - self._action_start_time >= self._pause_duration:
                self._start_forward_movement()
    
    def _start_forward_movement(self):
        """Initiates forward movement"""
        self._current_action = RobotAction.MOVE_STRAIGHT
        self._action_start_time = time.time()
        self._move_forward()
        self.get_logger().info('Moving forward')
    
    def _prepare_for_rotation(self):
        """Prepares robot for rotation by stopping and entering pause state"""
        self._stop_robot()
        self._current_action = RobotAction.PAUSE
        self._action_start_time = time.time()
        self.get_logger().info('Pausing before rotation')
    
    def _complete_rotation(self):
        """Completes rotation and prepares for next movement"""
        self._stop_robot()
        self._sides_completed += 1
        
        if self._sides_completed >= 4:
            self._sides_completed = 0
            self.get_logger().info('Square pattern completed')
            
        self._current_action = RobotAction.PAUSE
        self._action_start_time = time.time()
    
    def _move_forward(self):
        """Commands robot to move forward"""
        cmd = Twist()
        cmd.linear.x = self._linear_velocity
        self._cmd_vel_pub.publish(cmd)
    
    def _rotate(self):
        """Commands robot to rotate"""
        cmd = Twist()
        cmd.angular.z = self._angular_velocity
        self._cmd_vel_pub.publish(cmd)
    
    def _stop_robot(self):
        """Commands robot to stop all movement"""
        cmd = Twist()
        self._cmd_vel_pub.publish(cmd)

def main(args=None):
    """Main function to initialize and run the node"""
    rclpy.init(args=args)
    
    try:
        controller = PathController()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        # Clean shutdown
        if 'controller' in locals():
            controller._stop_robot()
            controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()