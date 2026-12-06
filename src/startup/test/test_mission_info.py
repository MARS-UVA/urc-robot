"""Check elapsed time across delayed simulation clocks and clock resets."""

from unittest.mock import Mock

import rclpy
from rclpy.time import Time

from startup.mission_info import MissionInfoPublisher


def test_elapsed_time():
    """Wait for simulation time, advance it, and reset on a backward jump."""
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = MissionInfoPublisher()
    try:
        node.publisher = Mock()
        assert node.start_time is None
        clock = node.get_clock()
        for seconds, nanoseconds, expected in [
            (100, 0, '00:00:00'),
            (102, 500_000_000, '00:00:02'),
            (102, 500_000_000, '00:00:02'),
            (101, 0, '00:00:00'),
            (102, 0, '00:00:01'),
            (160, 0, '00:00:59'),
            (161, 0, '00:01:00'),
            (3700, 999_999_999, '00:59:59'),
            (3701, 0, '01:00:00'),
            (97346, 123_456_789, '27:00:45'),
        ]:
            clock.set_ros_time_override(Time(seconds=seconds, nanoseconds=nanoseconds))
            node.publish_info()
            message = node.publisher.publish.call_args.args[0]
            assert message.elapsed == expected
            assert message.get_fields_and_field_types() == {'elapsed': 'string'}
    finally:
        node.destroy_node()
        rclpy.shutdown()
