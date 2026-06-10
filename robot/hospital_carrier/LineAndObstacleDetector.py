#!/usr/bin/env python3

"""
LineAndObstacleDetector Node

@authors: Generated for Hospital Carrier Robot
@input: 
    - /camera/color/image_raw (sensor_msgs/Image): Color image from RealSense
    - /camera/aligned_depth_to_color/image_raw (sensor_msgs/Image): Depth image aligned to color
    - /camera/color/camera_info (sensor_msgs/CameraInfo): Camera calibration info

@output: 
    - hospital_carrier/line_and_obst (Vector3Stamped): Line angle (z) and distance (x)
    - hospital_carrier/obst_dists_on_paths (IntList): 7 obstacle distances in mm
    - hospital_carrier/obst_pass_side (String): Preferred obstacle pass side ("left" or "right")
    - hospital_carrier/is_line (Bool): Line visibility flag
    - hospital_carrier/debug_line_sector (Int16): Which sector (0-6) has line, or -1
    - hospital_carrier/camera_stream2 (Image): Passthrough color image for debug

This node performs:
1. Floor plane detection from depth image using camera mounting geometry
2. Line detection using HSV color filtering on floor area only
3. Obstacle distance calculation in 7 sectors using path masks
4. Determination of preferred obstacle pass side
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

import numpy as np
import cv2
import cv_bridge
import os
import math

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool, String, Int16
from geometry_msgs.msg import Vector3Stamped
from robot_ros2_msgs.msg import IntList


class LineAndObstacleDetector(Node):
    def __init__(self, rate=10):
        super().__init__('LineAndObstacleDetector')
        
        self.get_logger().info("Initializing LineAndObstacleDetector...")
        
        # CV Bridge for ROS <-> OpenCV conversions
        self.bridge = cv_bridge.CvBridge()
        
        # Subscribers (absolute paths for camera topics)
        self.create_subscription(Image, '/camera/color/image_raw', self.onColorImage, 10)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.onDepthImage, 10)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.onCameraInfo, 10)
        
        # Publishers (relative paths, will be prefixed with namespace)
        self.line_and_obst_pub = self.create_publisher(Vector3Stamped, 'line_and_obst', 10)
        self.obst_dists_pub = self.create_publisher(IntList, 'obst_dists_on_paths', 10)
        self.obst_pass_side_pub = self.create_publisher(String, 'obst_pass_side', 10)
        self.is_line_pub = self.create_publisher(Bool, 'is_line', 10)
        self.camera_stream_pub = self.create_publisher(Image, 'camera_stream2', 10)
        
        # Load parameters from config
        self.declare_parameters()
        self.load_parameters()
        
        # Pre-load path masks
        self.path_masks = self.load_path_masks()
        
        # State variables
        self.color_image = None
        self.depth_image = None
        self.camera_info = None
        self.camera_matrix = None
        self.distortion_coeffs = None
        
        # Timestamp tracking for sync
        self.color_time = 0
        self.depth_time = 0
        
        # Cache for floor distance calculations
        self.floor_distances = None
        
        # Initialize obstacle pass side
        self.last_pass_side = None
        self.pass_side_persistence_time = 0
        self.last_pass_side_time = 0
        
        # Create timer
        self.timer = self.create_timer(1.0/rate, self.run)
        
        self.get_logger().info("LineAndObstacleDetector initialized successfully")

    def declare_parameters(self):
        """Declare all ROS parameters"""
        # Camera parameters
        self.declare_parameter('camera_params.camera_vert_FOV', Parameter.Type.DOUBLE)
        self.declare_parameter('camera_params.camera_hor_FOV', Parameter.Type.DOUBLE)
        self.declare_parameter('camera_params.max_measurable_dist', Parameter.Type.INTEGER)
        
        # Line detector parameters
        self.declare_parameter('lineDetector_params.line_width', Parameter.Type.DOUBLE)
        self.declare_parameter('lineDetector_params.line_color_lower_hsv', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('lineDetector_params.line_color_higher_hsv', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('lineDetector_params.needed_road_width', Parameter.Type.INTEGER)
        
        # Camera mounting (from launch file, need to get from TF or params)
        self.declare_parameter('camera_mounting_angle', Parameter.Type.DOUBLE)
        self.declare_parameter('camera_mounting_height', Parameter.Type.DOUBLE)

    def load_parameters(self):
        """Load and process all parameters"""
        # Camera FOV parameters (in degrees, convert to radians)
        self.camera_vert_FOV = np.deg2rad(
            self.get_parameter('camera_params.camera_vert_FOV').value
        )
        self.camera_hor_FOV = np.deg2rad(
            self.get_parameter('camera_params.camera_hor_FOV').value
        )
        self.max_measurable_dist = self.get_parameter('camera_params.max_measurable_dist').value / 1000.0  # mm to m
        
        # Line detector parameters
        self.line_width = self.get_parameter('lineDetector_params.line_width').value
        lower_hsv = self.get_parameter('lineDetector_params.line_color_lower_hsv').value
        higher_hsv = self.get_parameter('lineDetector_params.line_color_higher_hsv').value
        self.line_color_lower_hsv = np.array(lower_hsv, dtype=np.uint8)
        self.line_color_higher_hsv = np.array(higher_hsv, dtype=np.uint8)
        self.needed_road_width = self.get_parameter('lineDetector_params.needed_road_width').value / 1000.0  # mm to m
        
        # Camera mounting - try to get from parameters, default to launch file values
        try:
            self.camera_mounting_angle = np.deg2rad(
                self.get_parameter('camera_mounting_angle').value
            )
        except:
            self.camera_mounting_angle = np.deg2rad(24.2)  # default from launch
            
        try:
            self.camera_mounting_height = self.get_parameter('camera_mounting_height').value
        except:
            self.camera_mounting_height = 1.51  # default from launch in meters
            
        self.get_logger().info(
            f"Camera params: VFOV={np.rad2deg(self.camera_vert_FOV):.1f}°, "
            f"HFOV={np.rad2deg(self.camera_hor_FOV):.1f}°, angle={np.rad2deg(self.camera_mounting_angle):.1f}°, "
            f"height={self.camera_mounting_height:.2f}m"
        )
        self.get_logger().info(
            f"Line color: lower={self.line_color_lower_hsv}, higher={self.line_color_higher_hsv}"
        )

    def load_path_masks(self):
        """Load the 7 path mask images"""
        masks = []
        
        # Try to find masks in package directory
        package_path = os.path.dirname(os.path.abspath(__file__))
        masks_dirs = [
            os.path.join(package_path, '..', '..', 'image_masks'),
            os.path.join(package_path, '..', 'image_masks'),
            '/home/robot/robot_ros2/src/robot_ros2/image_masks',
            '/home/mikk/TehisInt/robot/robot/image_masks',
        ]
        
        for i in range(7):
            mask = None
            for dir_path in masks_dirs:
                mask_path = os.path.join(dir_path, f'pathmask_{i}.pbm')
                if os.path.exists(mask_path):
                    mask = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE)
                    if mask is not None:
                        mask = mask > 0
                        break
            
            if mask is None:
                # Create a default mask if file not found
                self.get_logger().warn(f"Path mask {i} not found, creating default")
                mask = np.zeros((480, 640), dtype=bool)
            
            masks.append(mask)
        
        self.get_logger().info(f"Loaded {len(masks)} path masks")
        return masks

    def onColorImage(self, msg):
        """Callback for color image"""
        try:
            self.color_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.color_time = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            # self.get_logger().info(f"Received color image {self.color_image.shape}")
        except Exception as e:
            self.get_logger().error(f"Error converting color image: {e}")

    def onDepthImage(self, msg):
        """Callback for aligned depth image"""
        try:
            # RealSense depth images are in mm (uint16), convert to meters (float32)
            depth_cv = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            self.depth_image = depth_cv.astype(np.float32) / 1000.0  # mm to m
            self.depth_time = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            # self.get_logger().info(f"Received depth image {self.depth_image.shape}")
        except Exception as e:
            self.get_logger().error(f"Error converting depth image: {e}")

    def onCameraInfo(self, msg):
        """Callback for camera info"""
        try:
            self.camera_info = msg
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.distortion_coeffs = np.array(msg.d)
            # self.get_logger().info(f"Received camera info")
        except Exception as e:
            self.get_logger().error(f"Error processing camera info: {e}")

    def calc_floor_distances(self, depth_shape):
        """Calculate expected floor distance for each pixel"""
        height, width = depth_shape
        floor_distances = np.zeros((height, width))
        
        for row in range(height):
            for col in range(width):
                floor_distances[row, col] = self.calc_floor_distance_pixel(row, col, height, width)
        
        return floor_distances

    def calc_floor_distance_pixel(self, row, col, height, width):
        """Calculate floor distance for a single pixel using trigonometry"""
        # Normalized coordinates (-1 to 1)
        x_norm = (col / width) * 2 - 1
        y_norm = (row / height) * 2 - 1
        
        # FOV adjustments (in radians)
        x_angle = x_norm * self.camera_hor_FOV / 2
        y_angle = y_norm * self.camera_vert_FOV / 2
        
        # Adjusted for camera mounting angle (camera looks down at angle from vertical)
        y_total = y_angle + self.camera_mounting_angle  # angle from vertical (downward is positive)
        
        # Distance to floor: height / sin(y_total)
        # Only valid if looking downward (y_total > 0 and y_total < 90°)
        if y_total > 0 and y_total < np.pi/2:
            floor_dist = self.camera_mounting_height / np.sin(y_total)
        else:
            floor_dist = float('inf')  # Looking up or too far down
            
        return floor_dist

    def create_floor_mask(self, depth_image, floor_distances):
        """Create a binary mask where floor is detected"""
        # Calculate absolute difference between actual depth and expected floor
        diff = np.abs(depth_image - floor_distances)
        
        # Threshold: accept pixels within tolerance or where floor is very far
        floor_tolerance = 0.05  # 5cm tolerance
        is_close_to_floor = diff < floor_tolerance
        
        # Also accept pixels where both are very far (beyond reliable measurement)
        is_far_away = (depth_image > self.max_measurable_dist) | (floor_distances > self.max_measurable_dist)
        
        # Valid depth measurements only
        valid_depth = depth_image > 0.1  # Filter out invalid depth (0 or very close)
        
        floor_mask = is_close_to_floor | is_far_away
        floor_mask = floor_mask & valid_depth
        
        # Clean up the mask with morphological operations
        kernel = np.ones((5, 5), np.uint8)
        floor_mask = cv2.morphologyEx(floor_mask.astype(np.uint8), cv2.MORPH_OPEN, kernel, iterations=2)
        floor_mask = floor_mask.astype(bool)
        
        return floor_mask

    def detect_line(self, color_image, floor_mask):
        """
        Detect line in the image using HSV filtering on floor area
        Returns: (is_line_found, line_angle, line_distance, line_sector)
        """
        if color_image is None or floor_mask is None:
            return False, 0.0, 0.0, -1
        
        # Convert to HSV
        hsv_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
        
        # Create line color mask
        line_mask = cv2.inRange(hsv_image, self.line_color_lower_hsv, self.line_color_higher_hsv)
        
        # Apply floor mask: line only on floor
        line_on_floor = cv2.bitwise_and(line_mask, line_mask, mask=floor_mask.astype(np.uint8))
        
        # Clean up the line mask
        kernel = np.ones((5, 5), np.uint8)
        line_on_floor = cv2.morphologyEx(line_on_floor, cv2.MORPH_CLOSE, kernel, iterations=2)
        
        # Find contours
        contours, _ = cv2.findContours(line_on_floor, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if len(contours) == 0:
            return False, 0.0, 0.0, -1
        
        # Find largest contour
        largest_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest_contour)
        
        # Skip very small detections (noise)
        if area < 100:  # Minimum area threshold
            return False, 0.0, 0.0, -1
        
        # Calculate centroid
        M = cv2.moments(largest_contour)
        if M["m00"] > 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            
            # Image dimensions
            img_height, img_width = color_image.shape[:2]
            img_center_x = img_width / 2
            img_bottom = img_height  # bottom of image
            
            # Calculate angle relative to bottom center
            dx = cx - img_center_x
            dy = img_bottom - cy  # positive is downward from bottom
            
            # If line is above center, angle is relative to bottom center
            line_angle = np.arctan2(-dx, dy)  # negative dx gives right, positive dx gives left
            
            # Calculate distance from camera
            # Use depth at line position if available and valid
            if (self.depth_image is not None and 
                0 <= cy < self.depth_image.shape[0] and 
                0 <= cx < self.depth_image.shape[1]):
                depth_at_line = self.depth_image[cy, cx]
                if depth_at_line > 0.1 and depth_at_line < self.max_measurable_dist:
                    # Horizontal distance = depth * cos(angle from camera)
                    # Angle from camera center to line
                    y_norm = ((cy / img_height) * 2 - 1) if img_height > 0 else 0
                    y_angle = y_norm * self.camera_vert_FOV / 2
                    y_total = y_angle + self.camera_mounting_angle
                    
                    if y_total > 0 and y_total < np.pi/2:
                        line_distance = depth_at_line * np.cos(y_total)
                    else:
                        line_distance = 0.0
                else:
                    line_distance = 0.0
            else:
                line_distance = 0.0
            
            # Determine which sector the line is in
            line_sector = self.find_sector_for_point(cx, cy)
            
            return True, line_angle, line_distance, line_sector
        
        return False, 0.0, 0.0, -1

    def find_sector_for_point(self, x, y):
        """Find which of the 7 sectors a point belongs to"""
        if self.path_masks is None or len(self.path_masks) == 0:
            return -1
        
        for i, mask in enumerate(self.path_masks):
            if mask.shape[0] > y and mask.shape[1] > x:
                if mask[y, x]:
                    return i
        return -1

    def find_sector_for_line_angle(self, line_angle):
        """Find sector based on line angle"""
        # This maps the line angle to the 7 sectors
        # sectors are at angles defined in ObstacleAvoidanceHelpers: [-0.78, -0.52, -0.26, 0.26, 0.52, 0.78] rad
        sector_choice_angles = [-0.78, -0.52, -0.26, 0.26, 0.52, 0.78]
        
        for i, angle in enumerate(sector_choice_angles):
            if line_angle < angle:
                return i
        return 6  # Last sector

    def calculate_obstacle_distances(self, depth_image, floor_mask):
        """Calculate obstacle distances for each of 7 path sectors"""
        if depth_image is None or floor_mask is None:
            return [10000] * 7  # Return max distances if no data
        
        obstacle_distances = [10000] * 7  # Initialize with large value (10m in mm)
        
        # Create inverse floor mask (obstacles are non-floor pixels with valid depth)
        obstacle_mask = ~floor_mask & (depth_image > 0.1) & (depth_image < self.max_measurable_dist)
        
        for i, path_mask in enumerate(self.path_masks):
            # Resize mask if necessary
            if path_mask.shape != depth_image.shape:
                path_mask_resized = cv2.resize(path_mask.astype(np.uint8), 
                                               (depth_image.shape[1], depth_image.shape[0]),
                                               interpolation=cv2.INTER_NEAREST)
                path_mask = path_mask_resized.astype(bool)
            
            # Get obstacle pixels in this sector
            sector_obstacles = obstacle_mask & path_mask
            
            if np.any(sector_obstacles):
                # Get depth values of obstacle pixels in this sector
                sector_depths = depth_image[sector_obstacles]
                
                # Calculate horizontal distances for each obstacle pixel
                obstacle_pixels = np.where(sector_obstacles)
                min_distance = float('inf')
                
                for y, x in zip(obstacle_pixels[0], obstacle_pixels[1]):
                    depth = depth_image[y, x]
                    if depth <= 0:
                        continue
                    
                    # Calculate horizontal distance
                    horizontal_dist = self.depth_to_horizontal_distance(depth, y, x, depth_image.shape)
                    
                    if horizontal_dist < min_distance:
                        min_distance = horizontal_dist
                
                # Store as mm
                if min_distance < float('inf'):
                    obstacle_distances[i] = int(min_distance * 1000)
                else:
                    obstacle_distances[i] = 10000
            else:
                obstacle_distances[i] = 10000  # No obstacles, max distance
        
        return obstacle_distances

    def depth_to_horizontal_distance(self, depth, row, col, image_shape):
        """Convert depth (distance from camera) to horizontal distance (along floor)"""
        height, width = image_shape
        
        # Normalized coordinates
        x_norm = (col / width) * 2 - 1
        y_norm = (row / height) * 2 - 1
        
        # FOV adjustments
        x_angle = x_norm * self.camera_hor_FOV / 2
        y_angle = y_norm * self.camera_vert_FOV / 2
        
        # Total vertical angle from camera optical axis
        y_total = y_angle + self.camera_mounting_angle
        
        # Horizontal distance
        if y_total > 0 and y_total < np.pi/2:
            horizontal_dist = depth * np.cos(y_total)
        else:
            horizontal_dist = float('inf')
        
        return horizontal_dist

    def determine_pass_side(self, obst_dists):
        """Determine preferred side for passing obstacles"""
        # Left sectors: 0, 1, 2
        # Right sectors: 4, 5, 6
        # Center: 3
        
        left_dist = np.mean([obst_dists[i] for i in [0, 1, 2]])
        right_dist = np.mean([obst_dists[i] for i in [4, 5, 6]])
        center_dist = obst_dists[3]
        
        threshold = 1.1  # 10% difference threshold
        
        current_time = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec / 1e9
        
        # Persist pass side for a short time
        if self.last_pass_side is not None and current_time - self.last_pass_side_time < 1.0:
            return self.last_pass_side
        
        if left_dist > right_dist * threshold:
            self.last_pass_side = "left"
            self.last_pass_side_time = current_time
            return "left"
        elif right_dist > left_dist * threshold:
            self.last_pass_side = "right"
            self.last_pass_side_time = current_time
            return "right"
        else:
            # No clear preference
            return self.last_pass_side if self.last_pass_side else "left"

    def run(self):
        """Main processing loop"""
        if self.color_image is None or self.depth_image is None:
            # self.get_logger().warn_once("Waiting for camera images...")
            return
        
        # Check if images are synchronized (within 100ms)
        time_diff = abs(self.color_time - self.depth_time)
        if time_diff > 0.1:  # 100ms max sync difference
            # self.get_logger().warn_once(f"Image sync issue: {time_diff:.3f}s")
            return
        
        try:
            # Calculate floor distances if not cached or image size changed
            if (self.floor_distances is None or 
                self.floor_distances.shape != self.depth_image.shape):
                self.floor_distances = self.calc_floor_distances(self.depth_image.shape)
            
            # Create floor mask
            floor_mask = self.create_floor_mask(self.depth_image, self.floor_distances)
            
            # Detect line
            is_line, line_angle, line_distance, _ = self.detect_line(
                self.color_image, floor_mask
            )
            
            # Calculate obstacle distances
            obst_dists = self.calculate_obstacle_distances(self.depth_image, floor_mask)
            
            # Determine pass side
            pass_side = self.determine_pass_side(obst_dists)
            
            # Publish messages
            self.publish_messages(
                is_line, line_angle, line_distance, 
                obst_dists, pass_side
            )
            
        except Exception as e:
            self.get_logger().error(f"Error in processing loop: {e}")
            import traceback
            traceback.print_exc()

    def publish_messages(self, is_line, line_angle, line_distance, 
                         obst_dists, pass_side):
        """Publish all detected data to ROS topics"""
        # Publish line_and_obst (Vector3Stamped)
        line_msg = Vector3Stamped()
        line_msg.header.stamp = self.get_clock().now().to_msg()
        line_msg.header.frame_id = "camera_link"
        line_msg.vector.x = line_distance  # distance
        line_msg.vector.y = 0.0  # unused
        line_msg.vector.z = line_angle  # angle
        self.line_and_obst_pub.publish(line_msg)
        
        # Publish obst_dists_on_paths (IntList)
        obst_msg = IntList()
        obst_msg.data = [int(d) for d in obst_dists]
        self.obst_dists_pub.publish(obst_msg)
        
        # Publish obst_pass_side (String)
        pass_msg = String()
        pass_msg.data = pass_side if pass_side else ""
        self.obst_pass_side_pub.publish(pass_msg)
        
        # Publish is_line (Bool)
        line_bool = Bool()
        line_bool.data = is_line
        self.is_line_pub.publish(line_bool)
        
        # Publish camera_stream2 (Image)
        if self.color_image is not None:
            img_msg = self.bridge.cv2_to_imgmsg(self.color_image, encoding='bgr8')
            self.camera_stream_pub.publish(img_msg)

    def get_param(self, name, default=None):
        """Safely get a parameter"""
        try:
            return self.get_parameter(name).value
        except:
            return default


def main(args=None):
    rclpy.init(args=args)
    node = LineAndObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
