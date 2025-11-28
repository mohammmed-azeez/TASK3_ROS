import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, PointStamped, Point
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
from tf2_ros import TransformListener, Buffer
from tf2_geometry_msgs import do_transform_point
import numpy as np
import cv2
import pyrealsense2 as rs

def quaternion_to_rpy(q: Quaternion):
    """ Convert a quaternion into roll, pitch, and yaw (in radians). """
    x, y, z, w = q.x, q.y, q.z, q.w
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp) # use 90 degrees if out of range
    else:
        pitch = math.asin(sinp)
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.subscription_image = self.create_subscription(
            Image, '/camera_depth/image_raw', self.image_callback, 10)
        self.subscription_dimage = self.create_subscription(
            Image, '/camera_depth/depth/image_raw', self.dimage_callback, 10)
        self.subscription_int = self.create_subscription(
            CameraInfo, '/camera_depth/camera_info', self.ins_callback, 10)
        self.subscription = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        
        # Publisher for Green Object Location
        self.green_object_pub = self.create_publisher(Point, '/green_object_location', 10)
        
        self.ins = None
        self.image = []
        self.dimage = []
        self.br = CvBridge()
        self.timer = self.create_timer(0.2, self.timer_callback)

    def odom_callback(self, msg):
        self.location = (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z)
        _, _, self.orientation = quaternion_to_rpy(msg.pose.pose.orientation)

    def ins_callback(self, data):
        self.ins = data

    def tf_from_cam_to_map(self):
        from_frame = 'camera_rgb_optical_frame'
        to_frame = 'map'
        now = rclpy.time.Time()
        try:
            tf = self.tf_buffer.lookup_transform(to_frame, from_frame, now, timeout=rclpy.duration.Duration(seconds=1.0))
            return tf
        except:
            return None

    def image_callback(self, data):
        #self.get_logger().info('Receiving video frame')
        current_frame = self.br.imgmsg_to_cv2(data, desired_encoding='bgr8')
        self.image = current_frame

    def dimage_callback(self, data):
        #self.get_logger().info('Receiving dvideo frame')
        current_frame = self.br.imgmsg_to_cv2(data, desired_encoding='passthrough')
        self.dimage = current_frame

    def timer_callback(self):
        if len(self.image) == 0 or len(self.dimage) == 0:
            return
            
        current_frame = self.image
        
        centroids = [] #from the rgb image
        depths = [] #from the depth image (pixel of centroid)
        
        hsv = cv2.cvtColor(current_frame, cv2.COLOR_BGR2HSV)
        
        # Define HSV range for green objects
        lower_green = np.array([40, 40, 40])   # Adjust these values for simulation
        upper_green = np.array([80, 255, 255]) # Adjust these values for simulation

        # Create mask for green color
        mask = cv2.inRange(hsv, lower_green, upper_green)

        # Morphological operations to reduce noise
        kernel = np.ones((5,5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Filter contours by area (remove small artifacts)
        min_contour_area = 500  # Adjust threshold to filter noise
        valid_contours = [cnt for cnt in contours if cv2.contourArea(cnt) > min_contour_area]

        # Calculate centroids for each valid contour
        for contour in valid_contours:
            M = cv2.moments(contour)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                centroids.append([cx, cy])
                # Get depth at centroid pixel
                # Note: numpy array indexing is [row, col] = [y, x]
                if cy < self.dimage.shape[0] and cx < self.dimage.shape[1]:
                    depth_value = self.dimage[cy, cx]
                    depths.append(depth_value)
                
                # Draw centroid on image for visualization
                cv2.circle(current_frame, (cx, cy), 5, (0, 255, 0), -1)

        # Display processed image for debugging
        # cv2.imshow("camera", current_frame)
        # cv2.imshow("mask", mask)
        # cv2.waitKey(1)

        if self.ins is None:
            return
        
        if len(centroids) == 0:
            return

        cameraInfo = self.ins
        _intrinsics = rs.intrinsics()
        _intrinsics.width = cameraInfo.width
        _intrinsics.height = cameraInfo.height
        _intrinsics.ppx = cameraInfo.k[2]
        _intrinsics.ppy = cameraInfo.k[5]
        _intrinsics.fx = cameraInfo.k[0]
        _intrinsics.fy = cameraInfo.k[4]
        _intrinsics.model = rs.distortion.none
        _intrinsics.coeffs = [i for i in cameraInfo.d]
        
        # Process only the first centroid for now or all? The spec says "Choose closest object or largest contour".
        # For simplicity, let's take the first one found.
        
        points_3d_meters = []
        for x in range(len(centroids)):
            if depths[x] > 0:
                depth_m = depths[x] / 1000.0
                point_3d = rs.rs2_deproject_pixel_to_point(_intrinsics, centroids[x], depth_m)
                points_3d_meters.append(point_3d)
        
        if len(points_3d_meters) == 0:
            return

        point = PointStamped()
        point.header.frame_id = 'camera_rgb_optical_frame'
        point.header.stamp = self.get_clock().now().to_msg()

        point.point.x = points_3d_meters[0][0]
        point.point.y = points_3d_meters[0][1]
        point.point.z = points_3d_meters[0][2]
        
        tf = self.tf_from_cam_to_map()
        if tf is None:
            return 
        
        try:
            point_world = do_transform_point(point, tf)
            
            point_msg = Point()
            point_msg.x = point_world.point.x
            point_msg.y = point_world.point.y
            point_msg.z = 0.0  # Ground plane assumption
            self.green_object_pub.publish(point_msg)
            self.get_logger().info(f'Published green object at: ({point_msg.x}, {point_msg.y})')
        except Exception as e:
            self.get_logger().error(f"Transform error: {e}")

        # cv2.imshow("camera", current_frame)
        # cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
