#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math
from sensor_msgs.msg import LaserScan
from wheeltec_jetracer_msg.msg import LaserPosition

class LaserDetect(Node):
    def __init__(self):
        super().__init__('laser_detect')

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.register_scan,
            10
        )
        self.position_publisher = self.create_publisher(
            LaserPosition,
            '/laser_distance',
            3
        )

        # Add the debug log level.
        self.get_logger().info('Laser detection node started')
        # Record the waiting state before receiving the first data.
        self.first_scan_received = False

    def get_range_at_angle(self, ranges, angle_min, angle_increment, target_angle):
        'Read the range at a requested angle with bounds/validity checks. target_angle is in radians in the LiDAR frame, normally zero forward and increasing counterclockwise.'
        # Calculate the index.
        idx = int((target_angle - angle_min) / angle_increment)

        # Check bounds.
        if idx < 0 or idx >= len(ranges):
            self.get_logger().warning(
                f'Calculated index {idx} out of bounds [0, {len(ranges)}). '
                f'Angle {target_angle:.2f} rad, min {angle_min:.2f}, max {angle_min + len(ranges)*angle_increment:.2f}'
            )
            return -1.0

        # Average neighboring samples to smooth noise.
        window_size = 5
        start_idx = max(0, idx - window_size//2)
        end_idx = min(len(ranges), idx + window_size//2 + 1)

        valid_ranges = []
        for i in range(start_idx, end_idx):
            r = ranges[i]
            # Strictly reject invalid values: nonpositive, NaN, infinite or too distant.
            if 0.0 < r < 10.0 and not math.isnan(r) and not math.isinf(r):
                valid_ranges.append(r)

        if valid_ranges:
            return float(np.mean(valid_ranges))
        else:
            return -1.0

    def register_scan(self, scan_data):
        ranges = np.array(scan_data.ranges)

        if len(ranges) == 0:
            self.get_logger().warning('Received empty laser scan')
            return

        if not self.first_scan_received:
            self.get_logger().info(
                f'First scan received: {len(ranges)} points, '
                f'angle_min: {scan_data.angle_min:.2f}, '
                f'angle_max: {scan_data.angle_min + len(ranges)*scan_data.angle_increment:.2f}, '
                f'increment: {scan_data.angle_increment:.4f}'
            )
            self.first_scan_received = True

        # Common LiDAR coordinate convention:
        # Zero degrees usually points forward, along positive X.
        angle_front = 0.0
        angle_right_5 = math.radians(-5)
        angle_left_45 = math.radians(45)
        angle_left_75 = math.radians(75)

        # Try two common conventions:
        # First assume zero degrees points forward (standard right-handed coordinates).
        dist_front = self.get_range_at_angle(
            ranges, scan_data.angle_min, scan_data.angle_increment, angle_front
        )

        # If the forward sample is -1, the scan range may differ; try the alternative.
        if dist_front < 0:
            # Try mapping zero to the array center for a -pi to +pi scan.
            mid_idx = len(ranges) // 2
            dist_front = float(ranges[mid_idx]) if 0 < ranges[mid_idx] < 10 else -1.0

        # Five degrees to the right.
        dist_r5 = self.get_range_at_angle(
            ranges, scan_data.angle_min, scan_data.angle_increment, angle_right_5
        )

        dist_l45 = self.get_range_at_angle(
            ranges, scan_data.angle_min, scan_data.angle_increment, angle_left_45
        )

        dist_l75 = self.get_range_at_angle(
            ranges, scan_data.angle_min, scan_data.angle_increment, angle_left_75
        )
        # Publish data.
        position_msg = LaserPosition()
        position_msg.distance_front = dist_front
        position_msg.distance_r5 = dist_r5
        position_msg.distance_l45 = dist_l45
        position_msg.distance_l75 = dist_l75
        self.position_publisher.publish(position_msg)

        # Debug output every tenth iteration to avoid flooding the log.
        if hasattr(self, 'counter'):
            self.counter += 1
        else:
            self.counter = 0

        #if self.counter % 10 == 0:
        #    self.get_logger().info(
        #        f'Front: {dist_front:.2f}m, Right5: {dist_r5:.2f}m, Left45: {dist_l45:.2f}m, Left75: {dist_l75:.2f}m'
        #    )

def main(args=None):
    rclpy.init(args=args)
    node = LaserDetect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
