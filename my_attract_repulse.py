#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.duration import Duration
import numpy as np

# Imports for QoS settings
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

def normalize_angle(angle):
    """
    Normalize an angle to the range [-π, π).
    
    This function ensures angles are always in the standard range, which is
    important when working with LiDAR data where angles can wrap around.
    For example, an angle of 3π/2 becomes -π/2.
    
    Parameters:
        angle: Input angle in radians (can be any value)
    
    Returns:
        Normalized angle in the range [-π, π)
    """
    # The formula: (angle + π) % (2π) - π
    # This shifts the angle by π, takes modulo 2π, then shifts back
    # This ensures the result is always in [-π, π)
    return (angle + np.pi) % (2.0 * np.pi) - np.pi



class myattractrepulse(Node): 
    def __init__(self):
        super().__init__('my_attract_repulse')

        # Define a QoS profile with BEST_EFFORT reliability
        # QoS (Quality of Service) settings control how messages are delivered
        # BEST_EFFORT means messages may be dropped if the system is busy
        # This is appropriate for odometry data where real-time performance is more
        # important than guaranteed delivery of every message
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,  # Keep only the last N messages
            depth=10,  # Keep the last 10 messages in the queue
            reliability=QoSReliabilityPolicy.BEST_EFFORT  # Allow message loss for speed
        )

        # Publisher for velocity commands
        self.cmd_vel_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        # Subscriber for odometry data with BEST_EFFORT QoS
        self.odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self.callback_odom,
            qos_profile
        )

        # Initialize position variables to None
        # These will be set when we receive the first odometry message
        self.x = None   # X position in meters
        self.y = None   # Y position in meters
        self.yaw = None # Orientation angle in radians

        # Wait for the first odometry message to be received
        # This is important because we need initial position data before we can
        # calculate movements. Without this wait, the control methods would fail
        # because they depend on knowing the starting position.
        while self.x is None or self.y is None or self.yaw is None:
            # Process callbacks to receive the odometry message
            rclpy.spin_once(self, timeout_sec=0.1)
        
        # Subscriber for LiDAR scan data
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.callback_scan, qos_profile)

        # Initialize minimum distance variables for each sector
        self.front_min = 10
        self.right_min = 10
        self.left_min = 10
        

    def callback_odom(self, msg):
        """
        Callback function that is called whenever a new odometry message is received.
        
        Odometry provides the robot's estimated position and orientation based on
        wheel encoders and other sensors. This callback updates our knowledge of
        where the robot currently is.
        
        Parameters:
            msg: Odometry message containing pose (position + orientation) information
        """
        # Extract the X coordinate from the odometry message
        # The message structure is: msg.pose.pose.position.x
        self.x = msg.pose.pose.position.x
        # Extract the Y coordinate
        self.y = msg.pose.pose.position.y
        # Extract the yaw (rotation around Z-axis) from the quaternion
        # Quaternions are used to represent 3D rotations, but we only need the yaw angle
        self.yaw = self.get_yaw_from_quaternion(msg.pose.pose.orientation)

    #will need to update this function
    def callback_scan(self, data):
        """
          -  Front sector: -15° to +15°     ( -0.26 rad to +0.26 rad )
          -  Right sector: -180° to -15°    ( -3.14 rad to -0.26 rad )
          -  Left sector:  +15° to +180°    ( +0.26 rad to +3.14 rad )
        """

        # Sector boundaries in the shifted coordinate system
        front_min_angle = np.deg2rad(-15)   # -15°
        front_max_angle = np.deg2rad(15)    # +15°
        right_min_angle = -np.pi            # -180°
        right_max_angle = np.deg2rad(-15)   # -15°
        left_min_angle  = np.deg2rad(15)    # +15°
        left_max_angle  = np.pi             # +180°

        # Initialize minimum distances with sensor's maximum range
        front_min = data.range_max
        right_min = data.range_max
        left_min  = data.range_max
        #Initialize angles of closest obstacles to None
        angle_f = None
        angle_r = None
        angle_l = None

        # Iterate through each distance reading and calculate shifted angle
        angle = data.angle_min
        for r in data.ranges:
            # Skip invalid readings
            if r == 0.0 or r < data.range_min:
                angle += data.angle_increment
                continue

            # Shift angle by +π/2 so that "front" is 0 in the code
            # LiDAR sensors typically have 0° at the back or side, so we rotate
            # the coordinate system to make the front of the robot 0°
            # shifted_angle = angle + np.pi / 2 # NOT NEEDED BECAUSE MY 0 degree is front
            shifted_angle = angle
            # Normalize to ensure the angle is in [-π, π)
            shifted_angle = normalize_angle(shifted_angle)

            # Check which sector the shifted angle belongs to
            if front_min_angle <= shifted_angle <= front_max_angle:
                # Front sector
                if r < front_min:
                    front_min = r
                    angle_f = shifted_angle  # Save the angle of the closest front obstacle
            elif right_min_angle <= shifted_angle < right_max_angle:
                # Right sector
                if r < right_min:
                    right_min = r
                    angle_r = shifted_angle  # Save the angle of the closest right obstacle
            elif left_min_angle < shifted_angle <= left_max_angle:
                # Left sector
                if r < left_min:
                    left_min = r
                    angle_l = shifted_angle  # Save the angle of the closest left obstacle

            angle += data.angle_increment

        # Save results for use in go_to()
        self.front_min = front_min
        self.right_min = right_min
        self.left_min  = left_min
        #save angles of closest obstacles for potential use in force calculations
        self.angle_f = angle_f
        self.angle_r = angle_r
        self.angle_l = angle_l

        # Debug log
        self.get_logger().info(
           f"Front: {front_min:.2f} m, Right: {right_min:.2f} m, Left: {left_min:.2f} m"
        )
        
    def get_yaw_from_quaternion(self, quaternion):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw)
        Source https://automaticaddison.com/how-to-convert-a-quaternion-into-euler-angles-in-python
        For a mobile robot moving on a flat surface, we only need the yaw angle
        (rotation around the vertical Z-axis), which tells us which direction
        the robot is facing.
        
        Parameters: quaternion: Quaternion object with x, y, z, w components
        
        Returns: yaw: Rotation angle around Z-axis in radians [0 to 2π]
        """
        
        roll = math.atan2(2.0*(quaternion.w*quaternion.x + quaternion.y*quaternion.z), 1.0 - 2.0*(quaternion.x*quaternion.x + quaternion.y*quaternion.y))
        tmp = 2.0*(quaternion.w*quaternion.y - quaternion.z*quaternion.x)
        if tmp > 1.0:
            tmp = 1.0
        elif tmp < -1.0:
            tmp = -1.0
        pitch = math.asin(tmp)
        yaw = math.atan2(2.0*(quaternion.w*quaternion.z + quaternion.x*quaternion.y), 1.0 - 2.0*(quaternion.y*quaternion.y + quaternion.z*quaternion.z))
        
        return yaw

    #modify function to impliment attractiverepulsive force method
    def go_to(self, x_target, y_target, kp_linear = 1.0, kp_rotation = 1.0):
        """
        Use P control.
        First, rotate to correct angle.
        Then, move forward.
        Avoid if obstacle.
        
        Parameters:
            x_target, y_target: Target position
            kp_linear, kp_rotation: P control

        magnitude of repulsive force:

            0 if distance>threshold
            (1/distance - 1/threshold)^2 if distance<threshold
        
        Attractive force:

        Repulsive force:

        Resultant force:
            Fc = Fa + nu*Fr
        """
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'odom'
        
        # Record the starting position and orientation
        x0 = self.x
        y0 = self.y
        yaw0 = self.yaw
        min_dist = 10
        # Go to target
        while np.sqrt((x_target - self.x)**2 + (y_target - self.y)**2) > 0.1: # 0.1 error tolerance
        
            threshold = 1.0 # minimum distance to obstacle
            nu = 1.0 # repulsive force weight
            min_dist=min(self.front_min,self.right_min,self.left_min)
            
            target_angle = math.atan2((y_target - self.y),( x_target - self.x))
            #while abs(target_angle - self.yaw) > 0.01: # 0.01 error tolerance (less than 1 degree)
            if min_dist >= threshold:
                # Rotate first
                if abs(target_angle - self.yaw) > 0.01: # 0.01 error tolerance (less than 1 degree)
                    error_rotation = target_angle - self.yaw
                    twist_msg.twist.linear.x = 0.0
                    twist_msg.twist.linear.y = 0.0
                    twist_msg.twist.linear.z = 0.0
                    twist_msg.twist.angular.x = 0.0
                    twist_msg.twist.angular.y = 0.0
                    twist_msg.twist.angular.z = kp_rotation*error_rotation #negative is clockwise
                    # Publish the velocity command
                    self.cmd_vel_pub.publish(twist_msg)
                    # Process callbacks to update position from odometry
                    rclpy.spin_once(self, timeout_sec=0.1)
            
            #if self.front_min is not None and self.front_min > threshold: # no obstacle
                else:
                    error_linear = np.sqrt((x_target - self.x)**2 + (y_target - self.y)**2)
                    twist_msg.twist.linear.x = kp_linear*error_linear # move towards target
                    twist_msg.twist.linear.y = 0.0
                    twist_msg.twist.linear.z = 0.0
                    twist_msg.twist.angular.x = 0.0
                    twist_msg.twist.angular.y = 0.0
                    twist_msg.twist.angular.z = 0.0
                    # Publish the velocity command
                    self.cmd_vel_pub.publish(twist_msg)
                    # Process callbacks to update position from odometry
                    rclpy.spin_once(self, timeout_sec=0.1)

            #Needs changed to implement attractive repulsive force method
            #elif self.front_min is not None and self.front_min < threshold: # obstacle in front
            else:    
                #Magnitude of repulsive force
                if self.front_min<=self.right_min and self.front_min<=self.left_min:
                    magFr = (1/self.front_min - 1/threshold)**2
                    angle_of_closest_obstacle = self.angle_f  # Use the angle of the closest front obstacle
                    Fr_x = magFr*nu*math.cos(angle_of_closest_obstacle + math.pi+self.yaw)  
                    Fr_y = magFr*nu*math.sin(angle_of_closest_obstacle + math.pi+self.yaw)

                elif self.right_min<self.front_min and self.right_min<self.left_min:
                    magFr = (1/self.right_min - 1/threshold)**2
                    angle_of_closest_obstacle = self.angle_r  # Use the angle of the closest right obstacle
                    Fr_x = magFr*nu*math.cos(angle_of_closest_obstacle + math.pi+self.yaw)  
                    Fr_y = magFr*nu*math.sin(angle_of_closest_obstacle + math.pi+self.yaw)

                else: #self.left_min<self.front_min and self.left_min<self.right_min:
                    magFr = (1/self.left_min - 1/threshold)**2
                    angle_of_closest_obstacle = self.angle_l  # Use the angle of the closest left obstacle
                    Fr_x = magFr*nu*math.cos(angle_of_closest_obstacle + math.pi+self.yaw)  
                    Fr_y = magFr*nu*math.sin(angle_of_closest_obstacle + math.pi+self.yaw)

                #Direction of repulsive force
                if angle_of_closest_obstacle >0:
                    dirFr = angle_of_closest_obstacle- math.pi  # Repulsive force is in the opposite direction of the obstacle
                elif angle_of_closest_obstacle <0:
                    dirFr = angle_of_closest_obstacle + math.pi  # Repulsive force is in the opposite direction of the obstacle
                
                #Components for distance to target
                d_x = x_target - self.x
                d_y = y_target - self.y
                #magnitude of attractive force (distance to target)
                magFa = np.sqrt((d_x)**2 + (d_y)**2)

                #Attractive force vectors
                Fa_x = d_x/magFa
                Fa_y = d_y/magFa

                #Direction of attractive force
                dirFa = math.atan2((y_target - self.y),( x_target - self.x))

                #Resultant force
                magFc = magFa + nu*magFr
                #Resultant force vectors
                Fc_x = Fa_x + Fr_x
                Fc_y = Fa_y + Fr_y
                 
                #temporary target position
                x_temp = self.x + magFc*math.cos(dirFa + dirFr)
                y_temp = self.y + magFc*math.sin(dirFa + dirFr)
                
                #temporary target angle
                target_angle = math.atan2(Fc_y,Fc_x)
                
                error_rotation = normalize_angle(target_angle - self.yaw)

                angular_z = max(-kp_rotation,min(kp_rotation*error_rotation,kp_rotation)) 

                linear_scale = np.sqrt(Fc_x**2 + Fc_y**2)*max(0.0,math.cos(error_rotation))
                linear_x = max(0.0, min(kp_linear,linear_scale))
                #Move robot
                # while abs(error_rotation) > 0.01: # 0.01 error tolerance (less than 1 degree)
                twist_msg.twist.linear.x = linear_x
                twist_msg.twist.linear.y = 0.0
                twist_msg.twist.linear.z = 0.0
                twist_msg.twist.angular.x = 0.0
                twist_msg.twist.angular.y = 0.0
                twist_msg.twist.angular.z = angular_z
                # Publish the velocity command
                self.cmd_vel_pub.publish(twist_msg)
                # Process callbacks to update position from odometry
                rclpy.spin_once(self, timeout_sec=0.1)

                # while target_angle - self.yaw > 0.01: # 0.01 error tolerance (less than 1 degree)
                #     twist_msg.twist.linear.x = 0.5 # move forward
                #     twist_msg.twist.linear.y = 0.0
                #     twist_msg.twist.linear.z = 0.0
                #     twist_msg.twist.angular.x = 0.0
                #     twist_msg.twist.angular.y = 0.0
                #     twist_msg.twist.angular.z = 0.0
                #     # Publish the velocity command
                #     self.cmd_vel_pub.publish(twist_msg)
                #     # Process callbacks to update position from odometry
                #     rclpy.spin_once(self, timeout_sec=0.1)


        # Stop when we've reached the target distance
        self.stop()
    
    def stop(self):
        """Stop the robot by publishing zero velocities."""
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'odom'
        twist_msg.twist.linear.x = 0.0
        twist_msg.twist.linear.y = 0.0
        twist_msg.twist.linear.z = 0.0
        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    my_attract_repulse = myattractrepulse()

    try:
        # Example movement: Go to x = 8.0, y = 1.0 to match coursework requirements
        my_attract_repulse.go_to(8.0, 1.0)

    finally:
        my_attract_repulse.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
