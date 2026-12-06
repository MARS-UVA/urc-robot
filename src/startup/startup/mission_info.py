"""Publish elapsed mission time using the node's ROS clock."""

import rclpy
from rclpy.node import Node
from robot_actions.msg import MissionInfo


class MissionInfoPublisher(Node):
    """Treat node startup as mission start and publish progress at 1 Hz."""

    def __init__(self):
        super().__init__('mission_info')
        self.publisher = self.create_publisher(MissionInfo, 'mission_info', 10)
        now = self.get_clock().now()
        # A zero ROS clock means simulation time has not arrived yet.
        self.start_time = now if now.nanoseconds else None
        self.last_time = now
        self.timer = self.create_timer(1.0, self.publish_info)

    def publish_info(self):
        """Publish elapsed time, restarting if the ROS clock moves backward."""
        now = self.get_clock().now()
        if self.start_time is None or now < self.last_time:
            self.start_time = now
        self.last_time = now
        elapsed_seconds = (now - self.start_time).nanoseconds // 1_000_000_000
        hours, remainder = divmod(elapsed_seconds, 3600)
        minutes, seconds = divmod(remainder, 60)
        self.publisher.publish(MissionInfo(elapsed=f'{hours:02d}:{minutes:02d}:{seconds:02d}'))


def main(args=None):
    """Run the mission info publisher."""
    rclpy.init(args=args)
    node = MissionInfoPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
