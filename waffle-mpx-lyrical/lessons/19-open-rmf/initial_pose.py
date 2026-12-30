"""Send each robot's AMCL its start pose: its homeN from the graph, facing +x (the placement rule).

Saves clicking 2D Pose Estimate four times. Robots placed as maps/start_positions.png need nothing more;
if one scan still misses the walls, correct that robot with RViz afterwards.
"""

import argparse
import math
from pathlib import Path
import time
import os

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml

SIM_TIME = [Parameter('use_sim_time', value=True)] if os.environ.get('USE_SIM_TIME') == '1' else []


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--graph', type=Path, required=True)
    parser.add_argument('--names', nargs='+', required=True)
    parser.add_argument('--domains', type=int, nargs='+', required=True)
    parser.add_argument('--yaw', type=float, default=0.0, help='heading in the map, radians')
    args = parser.parse_args()
    if len(args.names) != len(args.domains):
        parser.error('one --domains entry per --names entry')
    vertices = yaml.safe_load(args.graph.read_text())['levels']['L1']['vertices']
    homes = {v[2]['name']: (float(v[0]), float(v[1])) for v in vertices}

    robots = []
    for name, domain in zip(args.names, args.domains):
        x, y = homes['home' + name[-1]]
        context = Context()
        context.init(args=[], domain_id=domain)
        node = Node(f'{name}_initial_pose', context=context, parameter_overrides=SIM_TIME)
        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(args.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(args.yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25 ** 2      # placed by hand: about 25 cm
        cov[35] = math.radians(15) ** 2  # and 15 degrees
        msg.pose.covariance = cov
        robots.append((name, domain, context, node, pub, msg))

    # With four Nav2 stacks starting at once AMCL can take a minute; without this pose the navigation
    # lifecycle gives up (no map -> base_link) and that robot never drives. Wait for all in parallel.
    waiting = list(robots)
    end = time.monotonic() + 90
    while waiting and time.monotonic() < end:
        for robot in [r for r in waiting if r[4].get_subscription_count()]:
            name, domain, _, node, pub, msg = robot
            for _ in range(3):  # AMCL may still be activating
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
                time.sleep(0.3)
            x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
            print(f'{name}: start pose ({x:.2f}, {y:.2f}) facing +x sent to domain {domain}', flush=True)
            waiting.remove(robot)
        time.sleep(0.2)
    for name, domain, *_ in waiting:
        print(f'{name}: AMCL(/initialpose) not found in domain {domain} within 90 s; set it in RViz')
    for _, _, context, node, *_ in robots:
        node.destroy_node()
        context.try_shutdown()

if __name__ == '__main__':
    main()
