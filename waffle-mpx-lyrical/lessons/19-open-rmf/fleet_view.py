"""Show every Waffle in one RViz: relay each robot domain into this terminal's ROS domain.

Frames get a robot prefix (waffle1/base_link) except the shared `map`. Topics become
/waffleN/scan, /waffleN/plan, /waffleN/robot_description; /map comes from any robot's Nav2.
RViz's 2D Pose Estimate on /waffleN/initialpose is forwarded to that robot's /initialpose.
Read-only otherwise: no goals or velocity commands are relayed.
"""

import argparse
import threading

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

LATCHED = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def frame(name, value):
    value = value.lstrip('/')
    return value if value in ('map', '') else f'{name}/{value}'


def renamed(name, msg):
    for t in msg.transforms:
        t.header.frame_id = frame(name, t.header.frame_id)
        t.child_frame_id = frame(name, t.child_frame_id)
    return msg


def relay(view, name, domain):
    context = Context()
    context.init(args=[], domain_id=domain)
    node = Node(f'{name}_view', context=context)
    out = f'/{name}'
    tf = view.create_publisher(TFMessage, '/tf', 100)
    tf_static = view.create_publisher(TFMessage, '/tf_static', LATCHED)
    scan = view.create_publisher(LaserScan, out + '/scan', qos_profile_sensor_data)
    plan = view.create_publisher(Path, out + '/plan', 10)
    model = view.create_publisher(String, out + '/robot_description', LATCHED)
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def scanned(msg):
        msg.header.frame_id = frame(name, msg.header.frame_id)
        scan.publish(msg)

    node.create_subscription(TFMessage, '/tf', lambda m: tf.publish(renamed(name, m)), 100)
    node.create_subscription(TFMessage, '/tf_static',
                             lambda m: tf_static.publish(renamed(name, m)), LATCHED)
    node.create_subscription(LaserScan, '/scan', scanned, qos_profile_sensor_data)
    node.create_subscription(Path, '/plan', plan.publish, 10)
    node.create_subscription(String, '/robot_description', model.publish, LATCHED)
    # Every robot serves the same map; take it from whichever Nav2 comes up first (one may be slow or down).
    node.create_subscription(OccupancyGrid, '/map', MAP.publish, LATCHED)
    view.create_subscription(PoseWithCovarianceStamped, out + '/initialpose', initial.publish, 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    return context


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domains', type=int, nargs='+', default=[59, 60, 61, 62], help='one per robot')
    parser.add_argument('--names', nargs='+', default=['waffle1', 'waffle2', 'waffle3', 'waffle4'],
                        help='robot names in --domains order (config/fleet_view.rviz shows waffle1-4)')
    args = parser.parse_args()
    if len(args.names) != len(args.domains):
        parser.error('give one --names entry per --domains entry')
    rclpy.init()
    view = Node('fleet_view')
    pairs = list(zip(args.names, args.domains))
    global MAP
    MAP = view.create_publisher(OccupancyGrid, '/map', LATCHED)
    contexts = [relay(view, name, d) for name, d in pairs]
    print('RELAY ' + ' '.join(f'{name}=domain{d}' for name, d in pairs), flush=True)
    try:
        rclpy.spin(view)
    except KeyboardInterrupt:
        pass
    finally:
        for context in contexts:
            context.try_shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
