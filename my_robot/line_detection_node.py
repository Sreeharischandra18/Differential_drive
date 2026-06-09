#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import cv2
from cv_bridge import CvBridge
import numpy as np
import math

class FastLineFollowingNode(Node):
    def __init__(self):
        super().__init__('fast_line_following_node')
        
        # Publishers and Subscribers
        self.image_subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_publisher = self.create_publisher(String, '/line_following/status', 10)
        self.processed_image_publisher = self.create_publisher(Image, '/camera/processed_image', 10)
        self.detection_overlay_publisher = self.create_publisher(Image, '/camera/detection_overlay', 10)
        
        self.bridge = CvBridge()
        
        # Image parameters
        self.image_width = 640
        self.image_height = 480
        self.center_x = self.image_width // 2
        
        # SIMPLE SPEED CONTROL - Just two speeds
        self.fast_speed = 0.4               # HIGH SPEED when line detected
        self.search_speed = 0.05            # Slow speed when searching
        
        # Control parameters - Tuned for fast movement
        self.kp = 0.004     # Slightly higher for responsive turning at speed
        self.ki = 0.0001
        self.kd = 0.003     # Higher derivative for stability at speed
        self.max_angular_vel = 1.0  # Allow faster turning
        
        # Error tracking
        self.previous_error = 0
        self.integral_error = 0
        
        # Line detection zones
        self.detection_height_start = 350
        self.detection_height_end = 470
        
        # Simple line lost handling
        self.line_lost_threshold = 3
        self.line_lost_count = 0
        self.last_valid_center = self.center_x
        
        # Search behavior
        self.search_mode = False
        self.search_direction = 1
        self.search_count = 0
        
        self.get_logger().info('Fast Line Following Node Started - High Speed Mode!')
    
    def preprocess_image(self, image):
        """Simple but effective preprocessing"""
        # Convert to grayscale
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # Focus on detection region
        roi = gray[self.detection_height_start:self.detection_height_end, :]
        
        # Blur to reduce noise
        blurred = cv2.GaussianBlur(roi, (5, 5), 0)
        
        # Threshold for black line detection
        _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        
        # Alternative threshold
        mean_val = np.mean(blurred)
        if mean_val > 100:
            _, binary_alt = cv2.threshold(blurred, int(mean_val * 0.6), 255, cv2.THRESH_BINARY_INV)
        else:
            _, binary_alt = cv2.threshold(blurred, 60, 255, cv2.THRESH_BINARY_INV)
        
        # Choose better result
        otsu_pixels = np.sum(binary > 0)
        manual_pixels = np.sum(binary_alt > 0)
        
        if 500 < otsu_pixels < 15000:
            binary = binary
        elif 500 < manual_pixels < 15000:
            binary = binary_alt
        else:
            _, binary = cv2.threshold(blurred, 80, 255, cv2.THRESH_BINARY_INV)
        
        # Clean up the image
        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        binary = cv2.erode(binary, kernel, iterations=1)
        binary = cv2.dilate(binary, kernel, iterations=2)
        
        return binary
    
    def detect_line_center(self, binary_roi):
        """Simple line center detection"""
        height, width = binary_roi.shape
        total_pixels = np.sum(binary_roi > 0)
        
        if total_pixels < 100:
            return None
        
        best_center = None
        best_confidence = 0
        
        # Method 1: Contour detection
        contours, _ = cv2.findContours(binary_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        for contour in contours:
            area = cv2.contourArea(contour)
            
            if 100 < area < 8000:
                x, y, w, h = cv2.boundingRect(contour)
                
                if w > 15:
                    center = x + w // 2
                    confidence = min(1.0, area / 2000.0)
                    
                    if confidence > best_confidence:
                        best_confidence = confidence
                        best_center = center
        
        # Method 2: Histogram method (fallback)
        if best_center is None:
            histogram = np.sum(binary_roi, axis=0)
            
            if len(histogram) > 0:
                smoothed = cv2.GaussianBlur(histogram.astype(np.float32), (21, 1), 0).flatten()
                
                if np.max(smoothed) > 300:
                    best_center = np.argmax(smoothed)
        
        return best_center
    
    def calculate_control_command(self, line_center):
        """SIMPLIFIED: Fast movement when line detected, slow when searching"""
        twist = Twist()
        
        if line_center is not None:
            # LINE DETECTED - GO FAST!
            self.line_lost_count = 0
            self.search_mode = False
            self.search_count = 0
            
            # Calculate error
            error = line_center - self.center_x
            self.last_valid_center = line_center
            
            # PID Controller
            proportional = error
            self.integral_error += error
            self.integral_error = np.clip(self.integral_error, -1000, 1000)
            derivative = error - self.previous_error
            self.previous_error = error
            
            # Calculate angular velocity
            angular_vel = -(self.kp * proportional + self.ki * self.integral_error + self.kd * derivative)
            
            # SIMPLE SPEED LOGIC: Always go fast when line is detected
            linear_vel = self.fast_speed
            
            # Reduce angular corrections slightly at high speed for stability
            angular_vel *= 0.8
            
            # Limit angular velocity
            angular_vel = np.clip(angular_vel, -self.max_angular_vel, self.max_angular_vel)
            
            twist.linear.x = linear_vel
            twist.angular.z = angular_vel
            
            status = f"FAST FOLLOWING - Error: {error:.0f}px, Speed: {linear_vel:.2f}m/s, Turn: {angular_vel:.2f}rad/s"
                
        else:
            # Line lost - search behavior
            self.line_lost_count += 1
            
            if self.line_lost_count <= self.line_lost_threshold:
                # Continue forward briefly at slow speed
                twist.linear.x = self.search_speed
                twist.angular.z = 0.0
                status = f"Line lost - moving forward ({self.line_lost_count}/{self.line_lost_threshold})"
            else:
                # Search for line
                self.search_mode = True
                self.search_count += 1
                
                if self.search_count < 15:
                    # Turn in place towards last known position
                    twist.linear.x = 0.0
                    last_error = self.last_valid_center - self.center_x
                    search_dir = 1 if last_error > 0 else -1
                    twist.angular.z = search_dir * 0.5
                elif self.search_count < 30:
                    # Move forward while turning
                    twist.linear.x = self.search_speed
                    twist.angular.z = self.search_direction * 0.4
                else:
                    # Try opposite direction
                    twist.linear.x = self.search_speed
                    twist.angular.z = -self.search_direction * 0.5
                    
                    if self.search_count >= 45:
                        self.search_count = 0
                        self.search_direction *= -1
                
                status = f"Searching for line - Phase {min(3, (self.search_count // 15) + 1)}"
        
        # Publish command and status
        self.cmd_vel_publisher.publish(twist)
        
        status_msg = String()
        status_msg.data = status
        self.status_publisher.publish(status_msg)
        
        return twist
    
    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # Preprocess image
            binary_roi = self.preprocess_image(cv_image)
            
            # Detect line center
            line_center = self.detect_line_center(binary_roi)
            
            # Calculate and publish control command
            twist = self.calculate_control_command(line_center)
            
            # Create visualization
            self.publish_debug_visualization(cv_image, binary_roi, line_center)
            
        except Exception as e:
            self.get_logger().error(f'Error in image processing: {str(e)}')
    
    def publish_debug_visualization(self, original, binary_roi, line_center):
        """Simple debug visualization"""
        try:
            # Create processed image
            processed_viz = cv2.cvtColor(original, cv2.COLOR_BGR2GRAY)
            processed_viz = cv2.cvtColor(processed_viz, cv2.COLOR_GRAY2BGR)
            
            # Highlight ROI
            cv2.rectangle(processed_viz, (0, self.detection_height_start), 
                         (self.image_width, self.detection_height_end), (0, 255, 0), 2)
            
            # Show binary ROI
            binary_bgr = cv2.cvtColor(binary_roi, cv2.COLOR_GRAY2BGR)
            processed_viz[self.detection_height_start:self.detection_height_end, :] = binary_bgr
            
            # Create overlay
            overlay = original.copy()
            
            # Draw center reference line
            cv2.line(overlay, (self.center_x, 0), (self.center_x, self.image_height), (255, 255, 255), 2)
            
            # Draw detection zone
            zone_color = (0, 255, 255) if line_center is not None else (0, 255, 0)
            zone_text = "FAST FOLLOWING ZONE" if line_center is not None else "DETECTION ZONE"
            
            cv2.rectangle(overlay, (0, self.detection_height_start), 
                         (self.image_width, self.detection_height_end), zone_color, 2)
            cv2.putText(overlay, zone_text, (10, self.detection_height_start - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, zone_color, 2)
            
            if line_center is not None:
                # Draw detected line center
                y_center = (self.detection_height_start + self.detection_height_end) // 2
                cv2.circle(overlay, (line_center, y_center), 10, (0, 0, 255), -1)
                cv2.line(overlay, (line_center, self.detection_height_start), 
                        (line_center, self.detection_height_end), (0, 0, 255), 3)
                
                # Show error and speed
                error = line_center - self.center_x
                cv2.putText(overlay, f"FAST MODE - Error: {error:+d}px", (10, 30), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.putText(overlay, f"Speed: {self.fast_speed}m/s", (10, 70), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                    
            else:
                # No line detected
                cv2.putText(overlay, "LINE LOST", (10, 30), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                
                if self.search_mode:
                    cv2.putText(overlay, "SEARCHING...", (10, 70), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            
            # Simple speed indicator
            if line_center is not None:
                # Speed bar - always shows fast speed when line detected
                speed_bar_length = int(200 * 0.8)  # 80% of max bar length for fast speed
                cv2.rectangle(overlay, (self.image_width - 220, 10), 
                             (self.image_width - 220 + speed_bar_length, 25), (0, 255, 255), -1)
                cv2.rectangle(overlay, (self.image_width - 220, 10), 
                             (self.image_width - 20, 25), (255, 255, 255), 2)
                cv2.putText(overlay, "FAST", (self.image_width - 60, 45), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            
            # Publish images
            processed_msg = self.bridge.cv2_to_imgmsg(processed_viz, "bgr8")
            overlay_msg = self.bridge.cv2_to_imgmsg(overlay, "bgr8")
            
            self.processed_image_publisher.publish(processed_msg)
            self.detection_overlay_publisher.publish(overlay_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing debug images: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = FastLineFollowingNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
