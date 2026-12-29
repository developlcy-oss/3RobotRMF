"""Drop LiDAR returns from the robot's own body: /scan -> /scan_filtered for Nav2.

On the Waffle MPX the arm, camera mount and standoffs show up 5-10 cm from base_scan, inside the
footprint (front 0.125 m, sides 0.16 m). Nav2's collision monitor then sees a permanent obstacle
inside the robot and holds the velocity at zero ("Failed to make progress").
Returns closer than --min-range become +inf (no return); everything else passes unchanged.
"""

import argparse
import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--min-range', type=float, default=0.12, help='metres from base_scan')
    args = parser.parse_args()
    # Must stay inside the footprint, or real obstacles next to the robot would vanish.
    assert 0.0 < args.min_range < 0.125, 'keep --min-range inside the robot footprint'
    rclpy.init()
    node = rclpy.create_node('scan_filter')
    out = node.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)

    def filtered(msg):
        msg.ranges = [math.inf if r < args.min_range else r for r in msg.ranges]
        msg.range_min = max(msg.range_min, args.min_range)
        out.publish(msg)

    node.create_subscription(LaserScan, 'scan', filtered, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
