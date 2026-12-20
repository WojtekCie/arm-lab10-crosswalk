"""Action client: takes the goal from /crosswalk/goal, sends /cross_street and prints progress."""

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from crosswalk_interfaces.action import CrossStreet


def main():
    rclpy.init()
    node = Node('cross_client')
    goal = []
    node.create_subscription(PoseStamped, '/crosswalk/goal', lambda m: goal.append(m.pose.position),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, CrossStreet, '/cross_street')
    last = ['']

    def on_feedback(msg):
        f = msg.feedback
        text = f'{f.state:22s} light: {f.light}'
        if text != last[0]:
            last[0] = text
            node.get_logger().info(f'{text}  {f.distance_to_target:.1f} m to goal')

    try:
        client.wait_for_server()
        while not goal:
            rclpy.spin_once(node)
        request = CrossStreet.Goal(target=Point(x=goal[-1].x, y=goal[-1].y))
        sent = client.send_goal_async(request, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, sent)
        if not sent.result().accepted:
            node.get_logger().error('the server rejected the goal')
            return
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(node, done)
        r = done.result().result
        node.get_logger().info(
            f'{"SUCCESS" if r.success else "FAILURE"}: {r.message}; waiting {r.wait_time:.1f} s, '
            f'on the road {r.crossing_time:.1f} s, refuge: {"yes" if r.used_refuge else "no"}, '
            f'retreats: {r.retreats}')
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
