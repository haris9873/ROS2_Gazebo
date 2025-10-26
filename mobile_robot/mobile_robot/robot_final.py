import rclpy # ROS 2 client library for Python
from rclpy.node import Node
from geometry_msgs.msg import Twist #twist contains linear and angular velocity vector
from nav_msgs.msg import Odometry #sensor information for position, orientation, and velocities of robot.
from sensor_msgs.msg import LaserScan # for lidar
from tf_transformations import euler_from_quaternion
import time
import numpy as np
import math

# IMPLEMENTING POTENTIAL FIELD METHOD

# TOPICS
topic1 = '/cmd_vel' 
topic2 = '/odom' # FIX: Changed from '/odom1' to '/odom' to match the output topic of the Gazebo Differential Drive Plugin.
topic3 = '/scan'

rate_msg = 5 # Publish at 5 Hz

class ControllerNode(Node):
    def __init__(self,xdu,ydu,kau,kru,kthetau,gstaru,eps_orientu,eps_controlu):
        
        super().__init__('controller_node')
        
        # PARAMETERS
        self.xdp=xdu
        self.ydp=ydu
        self.kap=kau      # Attractive force gain
        self.krp=kru      # Repulsive force gain (used here as max linear speed limit too)
        self.kthetap=kthetau # Angular velocity gain
        self.gstarp=gstaru # Influence radius of repulsive force
        self.eps_orient=eps_orientu # Orientation tolerance to enable forward movement
        self.eps_control=eps_controlu # Distance tolerance for goal arrival
        
        # STATE & MESSAGES
        self.OdometryMsg = Odometry()
        self.LidarMsg = LaserScan ()
        self.initialTime = time.time()
        self.msgOdometryTime =time.time()
        self.msgLidarTime = time.time()
        self.controlVel = Twist()
        
        self.controlVel.linear.x=0.0
        self.controlVel.linear.y=0.0
        self.controlVel.linear.z=0.0
        
        self.controlVel.angular.x=0.0
        self.controlVel.angular.y=0.0
        self.controlVel.angular.z=0.0
        
        # PUBLISHERS AND SUBSCRIBERS
        self.ControlPublisher = self.create_publisher(Twist, topic1, 10)
        self.PoseSubscriber = self.create_subscription(Odometry, topic2,self.SensorCallbackPose, 10)
        self.LidarSubscriber = self.create_subscription(LaserScan,topic3,self.SensorCallbackLidar,10)
        
        # TIMER
        self.period=1.0/rate_msg
        self.timer = self.create_timer(self.period, self.ControlFunction)
        self.get_logger().info("Controller Node initialized with hybrid logic.")
        
    def orientationError(self,theta_,thetad_):
        """Calculates the minimum angle difference between current theta and desired thetad."""
        
        # Your custom logic for angle wrapping
        if (thetad_ > np.pi/2) and (thetad_ <= np.pi):
            if(theta_> -np.pi) and (theta_ <= -np.pi/2):
                theta_ = theta_ + 2*np.pi
        if (theta_ > np.pi/2) and (theta_ <= np.pi):
            if(thetad_> -np.pi) and (thetad_ <= -np.pi/2):
                thetad_ = thetad_ + 2*np.pi
                
        errorOrientation = thetad_ - theta_
        
        # Robustly ensure error is within [-pi, pi]
        errorOrientation = math.atan2(math.sin(errorOrientation), math.cos(errorOrientation))
        
        return errorOrientation
    
    def SensorCallbackPose(self,receivedMsg): #function for storing odometry data
        self.OdometryMsg=receivedMsg
        self.msgOdometryTime=time.time()
        
    def SensorCallbackLidar(self, receivedMsg): #function of storing lidar data
        self.LidarMsg=receivedMsg
        self.msgLidarTime=time.time()
        
    def ControlFunction(self):
        ka=self.kap 
        kr=self.krp 
        ktheta=self.kthetap 
        gstar=self.gstarp 
        
        # desired position coordinates
        xd=self.xdp 
        yd=self.ydp
        
        # current position and orientation
        x=self.OdometryMsg.pose.pose.position.x
        y=self.OdometryMsg.pose.pose.position.y
        
        # quaternian message
        quat = self.OdometryMsg.pose.pose.orientation
        quatl = [quat.x, quat.y, quat.z, quat.w]
        
        # extract angles, only yaw is changing
        [roll, pitch, yaw] = euler_from_quaternion(quatl)
        theta=yaw
        
        # extract lidar values
        LidarRanges = np.array(self.LidarMsg.ranges)
        
        # Check if Lidar data has been received to prevent crashes
        if LidarRanges.size == 0:
            # If no data is available, do not calculate complex forces
            return

        angle_min = self.LidarMsg.angle_min
        angle_increment = self.LidarMsg.angle_increment
        
        # Attractive Force
        # vectorD is the vector from robot (x, y) to goal (xd, yd)
        vectorD = np.array([[xd - x], [yd - y]])
        
        gradUa = ka*vectorD
        AF = gradUa
        
        # Initialize Repulsive Force
        RF = np.array([[0.0],[0.0]])
        
        # --- Repulsive Force Calculation ---
        indices_not_inf = np.where(~np.isinf(LidarRanges))[0]
        
        if len(indices_not_inf) > 0:
            
            # 1. Identify separate obstacles (clustering based on angle jump)
            diff_array = np.diff(indices_not_inf) 
            split_indices = np.where(np.abs(diff_array) > 1 )[0] + 1 
            partitioned_indices = np.split(indices_not_inf, split_indices)
            
            min_distances=[]
            min_distances_angles_local = [] 
            
            # 2. Find the closest point for each obstacle cluster
            for indices in partitioned_indices:
                if len(indices) == 0:
                    continue
                
                min_range_index_relative = np.argmin(LidarRanges[indices])
                min_index_absolute = indices[min_range_index_relative]
                
                min_distances.append(LidarRanges[min_index_absolute])
                
                # Calculate the local angle of the minimum distance point
                min_angle_local = angle_min + angle_increment * min_index_absolute
                min_distances_angles_local.append(min_angle_local)
            
            # 3. Calculate the Repulsive Force (RF) contribution for each closest point
            
            for i in range(len(min_distances)):
                g_val = min_distances[i] # Current distance to the closest point
                
                if g_val > gstar:
                    continue 
                
                # Calculate the gradient term 'pr'
                pr = kr * ((1/gstar) - (1/g_val)) * (1/((g_val)**3))
                
                # Repulsion direction vector (unit vector from obstacle to robot's center)
                angle_to_obstacle = min_distances_angles_local[i]
                repulsion_dir = np.array([[np.cos(angle_to_obstacle)], 
                                          [np.sin(angle_to_obstacle)]])
                
                gradUr_i = pr * repulsion_dir
                
                RF = RF + gradUr_i
                
            RF = -RF # Repulsive force should be AGAINST the gradient
            
        # Total Force (F)
        F = AF + RF
        
        # Desired Orientation (thetaD)
        thetaD = math.atan2(F[1,0], F[0,0])
        eorient = self.orientationError(theta,thetaD) # orientation error
            
        # --- Control Logic ---
        
        # Calculate linear speed proportional to force magnitude
        xvel_force_magnitude = np.linalg.norm(F,2)
        
        if(np.linalg.norm(vectorD,2) < self.eps_control): # Goal reached
            thetavel = 0.0
            xvel = 0.0
            self.get_logger().info(f"Goal Reached at ({x:.2f}, {y:.2f})!")
        else:
            # 1. Calculate Angular Velocity
            thetavel = ktheta * eorient
            
            # 2. Calculate Linear Velocity
            if(np.abs(eorient) > self.eps_orient): 
                # If error is too large, prioritize turning by setting linear velocity to 0
                xvel = 0.0
                self.get_logger().info(f'xvel=0.0 (Orient Error: {eorient:.2f} rad)')
            else:
                # If orientation error is acceptable, move forward
                xvel = xvel_force_magnitude
                self.get_logger().info(f'xvel={xvel:.2f} (Orient Error: {eorient:.2f} rad)')
                
            # 3. Apply Velocity Limits (User-defined limit)
            if(np.abs(xvel) > 2.6):
                xvel = 2.5
            
        self.controlVel.linear.x=xvel
        self.controlVel.linear.y=0.0
        self.controlVel.linear.z=0.0
        self.controlVel.angular.x=0.0
        self.controlVel.angular.y=0.0
        self.controlVel.angular.z=thetavel
        
        self.get_logger().info("sending the control command")
        self.ControlPublisher.publish(self.controlVel)
        self.get_logger().info(f"Received Pose: Time={(self.msgOdometryTime-self.initialTime):.3f}, (x,y,theta):({x:.3f},{y:.3f},{theta:.3f})")

def main(args=None):
    rclpy.init(args=args)
    
    # Goal Point
    xd_u = -7.0
    yd_u = 3.0
    
    # Control Parameters
    ka_u = 0.6
    kr_u = 5.0
    ktheta_u = 4.0
    gstar_u=4.0
    
    eps_orient_u = np.pi/10 # ~18 degrees
    eps_control_u = 0.2
    
    # Create the test node
    TestNode =ControllerNode(xd_u,yd_u,ka_u,kr_u,ktheta_u,gstar_u,eps_orient_u, eps_control_u)
    TestNode.get_logger().info("Test Publisher Node starting...")
    
    rclpy.spin(TestNode)
    
    # Ensure robot stops on shutdown
    stop_twist = Twist()
    TestNode.ControlPublisher.publish(stop_twist) 
    
    TestNode.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()
