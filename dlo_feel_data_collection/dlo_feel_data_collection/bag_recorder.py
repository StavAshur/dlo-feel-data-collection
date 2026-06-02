import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
import subprocess
import signal
import os
from datetime import datetime

class BagRecorderNode(Node):
    def __init__(self):
        super().__init__('bag_recorder_node')
        self.recording_process = None
        
        # 1. Declare the directory parameter (defaults to current directory if not set)
        self.declare_parameter('bag_output_directory', '.')
        
        self.srv_start = self.create_service(Trigger, 'start_recording', self.start_callback)
        self.srv_stop = self.create_service(Trigger, 'stop_recording', self.stop_callback)
        self.get_logger().info("Bag Recorder Node is ready.")

    def start_callback(self, request, response):
        if self.recording_process is not None:
            response.success = False
            response.message = "Recording is already in progress."
            return response

        # 2. Get the target directory from the parameter server
        output_dir = self.get_parameter('bag_output_directory').value
        
        # 3. Create the directory if it doesn't exist
        try:
            os.makedirs(output_dir, exist_ok=True)
        except Exception as e:
            self.get_logger().error(f"Failed to create directory {output_dir}: {e}")
            response.success = False
            response.message = "Failed to create output directory."
            return response

        # 4. Generate the full path for the bag
        bag_name = f"bag_{datetime.now().strftime('%Y_%m_%d_%H_%M_%S')}"
        full_bag_path = os.path.join(output_dir, bag_name)
        
        self.get_logger().info(f"Starting bag recording at: {full_bag_path}")
        self.recording_process = subprocess.Popen(
            ['ros2', 'bag', 'record', '-a', '-o', full_bag_path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )
        
        response.success = True
        response.message = f"Started recording: {full_bag_path}"
        return response

    def stop_callback(self, request, response):
        if self.recording_process is None:
            response.success = False
            response.message = "No recording in progress."
            return response

        self.get_logger().info("Stopping bag recording...")
        self.recording_process.send_signal(signal.SIGINT)
        self.recording_process.wait()
        self.recording_process = None
        
        response.success = True
        response.message = "Recording stopped and finalized."
        return response

def main(args=None):
    rclpy.init(args=args)
    node = BagRecorderNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()