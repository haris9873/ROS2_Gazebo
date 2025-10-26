import rclpy # ROS 2 client library for Python
from rclpy.node import Node
from geometry_msgs.msg import Twist
from time import sleep # Import sleep for initial delay

topic1 = 'cmd_vel' 
rate_msg = 5 # Publish at 5 Hz

def main(args=None):
    rclpy.init(args=args)
    
    # Create the test node
    TestNode = Node("test_publisher_node")
    TestNode.get_logger().info("Test Publisher Node starting...")
    
    # Define the publisher
    # QoS profile of 10 is standard for topics like cmd_vel
    publisher = TestNode.create_publisher(Twist, topic1, 10) 
    
    # Define the publishing rate object
    rate = TestNode.create_rate(rate_msg) 
    
    # Wait briefly for Gazebo and the controller to initialize
    TestNode.get_logger().info("Waiting 2 seconds for controller to initialize...")
    sleep(2.0)
    
    # --- Define Control Message (FIXED VELOCITY LIMITS) ---
    controlVel = Twist()
    
    # Components of linear velocity (use small, safe values)
    # Target linear speed: 0.5 m/s (Adjust this based on your differential drive limits)
    controlVel.linear.x = 0.5 
    controlVel.linear.y = 0.0
    controlVel.linear.z = 0.0
    
    # Component of angular velocityf
    # Target angular speed: 1.0 rad/s for turning (A gentle turn)
    controlVel.angular.x = 0.0
    controlVel.angular.y = 0.0
    controlVel.angular.z = 1.0
    
    
    TestNode.get_logger().info(
        f"Publishing command: Linear X={controlVel.linear.x}, Angular Z={controlVel.angular.z}"
    )

    # --- Publishing Loop ---
    # The loop should continue as long as ROS is running
    try:
        while rclpy.ok():
            publisher.publish(controlVel) # Publish the command
            # Process pending ROS events and wait for the specified rate
            rclpy.spin_once(TestNode, timeout_sec=0) # Process events without blocking
            rate.sleep()
    except KeyboardInterrupt:
        pass # Allow clean shutdown
    
    # --- Clean Shutdown: Stop the robot ---
    TestNode.get_logger().info("Shutting down node. Sending zero velocity...")
    
    stop_vel = Twist()
    stop_vel.linear.x = 0.0
    stop_vel.angular.z = 0.0
    publisher.publish(stop_vel)
    
    TestNode.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()
