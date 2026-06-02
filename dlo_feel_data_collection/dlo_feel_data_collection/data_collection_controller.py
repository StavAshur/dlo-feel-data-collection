import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import math
import random
import time
from std_srvs.srv import Trigger
from geometry_msgs.msg import Pose, Point, Quaternion
from control_msgs.action import GripperCommand
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import RobotState, Constraints, JointConstraint, PositionConstraint, OrientationConstraint, BoundingVolume
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
import scipy.spatial.transform as transform # For Euler/Quaternion math

class DataCollectionControllerNode(Node):
    def __init__(self):
        super().__init__('data_collection_controller_node')
        
        # Declare parameters
        self.declare_parameter('loop_duration_seconds', 60.0)
        self.declare_parameter('sampling_radius_meters', 0.1)
        self.declare_parameter('max_roll_diff_rad', 0.1)
        self.declare_parameter('max_pitch_diff_rad', 0.1)
        self.declare_parameter('max_yaw_diff_rad', 0.1)
        # self.declare_parameter('start_configuration', [0.0] * 7)
        self.declare_parameter('start_pose_xyz_quat', [0.355, -0.3, 0.58, 0.73, 0.658, 0.0, 0.0])

        # Service clients for recorder
        self.start_record_cli = self.create_client(Trigger, 'start_recording')
        self.stop_record_cli = self.create_client(Trigger, 'stop_recording')

        # Action client for Gripper (Adjust action name to match your Robotiq driver)
        self.gripper_cli = ActionClient(self, GripperCommand, '/robotiq_gripper_controller/gripper_cmd')

        # MoveIt Interfaces
        self.cartesian_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.move_group_cli = ActionClient(self, MoveGroup, '/move_action')

        # TF2 Setup for dynamic pose lookup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Action client for executing the computed trajectory
        self.execute_cli = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        
        self.group_name = 'manipulator' # Standard Kinova move group name

    def wait_for_services(self):
        self.get_logger().info("Waiting for /start_recording service...")
        self.start_record_cli.wait_for_service()
        
        self.get_logger().info("Waiting for /stop_recording service...")
        self.stop_record_cli.wait_for_service()
        
        self.get_logger().info("Waiting for /compute_cartesian_path service...")
        self.cartesian_cli.wait_for_service()
        
        self.get_logger().info("Waiting for /move_action action server...")
        self.move_group_cli.wait_for_server()
        
        self.get_logger().info("Waiting for /robotiq_gripper_controller/gripper_cmd action server...")
        self.gripper_cli.wait_for_server()
        
        self.get_logger().info("All services and actions connected!")

    def set_gripper(self, position):
        """Position: 0.0 (open) to 0.8 (closed for 2f-85)"""
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 100.0
        self.gripper_cli.send_goal_async(goal)
        time.sleep(1.0) # Wait for mechanical movement

    def sample_pose(self, base_pose):
        """Placeholder function to sample a pose around a base pose."""
        radius = self.get_parameter('sampling_radius_meters').value
        dr = self.get_parameter('max_roll_diff_rad').value
        dp = self.get_parameter('max_pitch_diff_rad').value
        dy = self.get_parameter('max_yaw_diff_rad').value

        new_pose = Pose()
        # Random point in ball
        r = radius * (random.random() ** (1/3))
        theta = random.uniform(0, 2 * math.pi)
        phi = random.uniform(0, math.pi)
        new_pose.position.x = base_pose.position.x + r * math.sin(phi) * math.cos(theta)
        new_pose.position.y = base_pose.position.y + r * math.sin(phi) * math.sin(theta)
        new_pose.position.z = base_pose.position.z + r * math.cos(phi)

        # Base orientation to Euler
        base_quat = [base_pose.orientation.x, base_pose.orientation.y, base_pose.orientation.z, base_pose.orientation.w]
        roll, pitch, yaw = transform.Rotation.from_quat(base_quat).as_euler('xyz')

        # Add bounded noise
        new_roll = roll + random.uniform(-dr, dr)
        new_pitch = pitch + random.uniform(-dp, dp)
        new_yaw = yaw + random.uniform(-dy, dy)

        # Back to quaternion
        new_quat = transform.Rotation.from_euler('xyz', [new_roll, new_pitch, new_yaw]).as_quat()
        new_pose.orientation.x = new_quat[0]
        new_pose.orientation.y = new_quat[1]
        new_pose.orientation.z = new_quat[2]
        new_pose.orientation.w = new_quat[3]
        
        return new_pose

    def execute_cartesian_motion(self, target_pose):
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.group_name = self.group_name
        req.waypoints = [target_pose]
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.start_state = RobotState()
        req.start_state.is_diff = True

        # 1. Compute Path
        future = self.cartesian_cli.call_async(req)
        while not future.done():
            time.sleep(0.05)
        response = future.result()

        if response.fraction < 0.95:
            self.get_logger().warn(f"Path planning incomplete (Fraction: {response.fraction}). Skipping.")
            return False

        # 2. Setup Execution Goal
        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = response.solution

        # 3. Start Recording
        self.start_record_cli.call_async(Trigger.Request())
        time.sleep(0.5) # Hardware/Bag buffer

        self.get_logger().info("Executing computed trajectory...")
        
        # 4. Execute the Trajectory
        exec_future = self.execute_cli.send_goal_async(exec_goal)
        while not exec_future.done():
            time.sleep(0.05)
            
        goal_handle = exec_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Trajectory execution rejected by server.")
            self.stop_record_cli.call_async(Trigger.Request())
            return False

        # Wait for movement to finish
        result_future = goal_handle.get_result_async()
        while not result_future.done():
            time.sleep(0.05)

        # 5. Stop Recording
        time.sleep(0.5) # Buffer after motion stops
        self.stop_record_cli.call_async(Trigger.Request())
        
        return True

    def run_process(self):
        self.wait_for_services()

# 1. Read Start Pose
        start_pose_params = self.get_parameter('start_pose_xyz_quat').value
        
        # Map XYZ + Quat to a standard geometry_msgs/Pose
        start_pose = Pose()
        start_pose.position.x = float(start_pose_params[0])
        start_pose.position.y = float(start_pose_params[1])
        start_pose.position.z = float(start_pose_params[2])
        
        # Directly map the quaternion values (No scipy transform needed here anymore!)
        start_pose.orientation.x = float(start_pose_params[3])
        start_pose.orientation.y = float(start_pose_params[4])
        start_pose.orientation.z = float(start_pose_params[5])
        start_pose.orientation.w = float(start_pose_params[6])

        self.get_logger().info(f"Attempting to move to start pose: XYZ {start_pose_params[0:3]} | Quat {start_pose_params[3:7]}")

        # Retry loop for planning and moving to the start pose
        max_attempts = 50
        start_pose_reached = False

        for attempt in range(max_attempts):
            self.get_logger().info(f"Start Pose Attempt {attempt + 1}/{max_attempts}...")
            
            goal_msg = MoveGroup.Goal()
            goal_msg.request.group_name = self.group_name
            goal_msg.request.allowed_planning_time = 5.0
            goal_msg.request.num_planning_attempts = 3
            
            constraints = Constraints()
            
            # Position Constraint 
            pc = PositionConstraint()
            pc.header.frame_id = "base_link"
            pc.link_name = "end_effector_link" 
            
            sphere = SolidPrimitive()
            sphere.type = SolidPrimitive.SPHERE
            sphere.dimensions = [0.01] 
            
            bv = BoundingVolume()
            bv.primitives.append(sphere)
            bv.primitive_poses.append(start_pose)
            
            pc.constraint_region = bv
            pc.weight = 1.0
            
            # Orientation Constraint 
            oc = OrientationConstraint()
            oc.header.frame_id = "base_link"
            oc.link_name = "end_effector_link"
            oc.orientation = start_pose.orientation
            oc.absolute_x_axis_tolerance = 0.05
            oc.absolute_y_axis_tolerance = 0.05
            oc.absolute_z_axis_tolerance = 0.05
            oc.weight = 1.0
            
            constraints.position_constraints.append(pc)
            constraints.orientation_constraints.append(oc)
            goal_msg.request.goal_constraints.append(constraints)
            
            # Send the Action Goal
            move_future = self.move_group_cli.send_goal_async(goal_msg)
            while not move_future.done(): 
                time.sleep(0.05)
                
            move_handle = move_future.result()
            
            if move_handle.accepted:
                res_future = move_handle.get_result_async()
                while not res_future.done(): 
                    time.sleep(0.05)
                
                result_code = res_future.result().result.error_code.val
                if result_code == 1:
                    self.get_logger().info("Successfully reached start pose!")
                    start_pose_reached = True
                    break
                else:
                    self.get_logger().warn(f"MoveIt Execution failed with error code: {result_code}")
            else:
                self.get_logger().warn("MoveIt rejected the start pose trajectory goal.")

            time.sleep(1.0)

        # Quit gracefully if we failed all attempts
        if not start_pose_reached:
            self.get_logger().error(f"Failed to reach start pose after {max_attempts} attempts. Quitting node.")
            return

        # ... (Continue to Step 2: Gripper routine) ...
        
        # 2. Gripper routine
        self.get_logger().info("Cycling gripper...")
        self.set_gripper(0.0) # Open
        time.sleep(3.0)
        self.set_gripper(0.8) # Close

        # 3. Dynamically read the base pose using TF2
        self.get_logger().info("Looking up current end-effector pose...")
        base_pose = Pose()
        try:
            trans = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time(), rclpy.duration.Duration(seconds=2.0))
            base_pose.position.x = trans.transform.translation.x
            base_pose.position.y = trans.transform.translation.y
            base_pose.position.z = trans.transform.translation.z
            base_pose.orientation = trans.transform.rotation
            self.get_logger().info("Base pose captured successfully.")
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().error(f"Could not get transform: {e}")
            return # Exit if we don't know where the arm is

        # 4. Start loop
        loop_duration = self.get_parameter('loop_duration_seconds').value
        end_time = time.time() + loop_duration

        self.get_logger().info("Starting data collection loop...")
        while time.time() < end_time and rclpy.ok():
            p_prime = self.sample_pose(base_pose)
            success = self.execute_cartesian_motion(p_prime)
            if success:
                self.get_logger().info("Cycle complete.")
            else:
                self.get_logger().info("Motion failed, returning to start and retrying...")
            
            time.sleep(1.0)

def main(args=None):
    rclpy.init(args=args)
    node = DataCollectionControllerNode()
    
    # Run the main process in a separate thread so ROS callbacks keep spinning
    import threading
    thread = threading.Thread(target=node.run_process)
    thread.start()
    
    rclpy.spin(node)
    thread.join()
    rclpy.shutdown()

if __name__ == '__main__':
    main()