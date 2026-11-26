#!/usr/bin/env python3
"""DRY RUN domain 59 only. Simulates safety and seat-facing event; never controls hardware."""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class Publisher(Node):
    def __init__(self):
        super().__init__('fake_receptionist_task_safety')
        self.start = time.monotonic()
        self.pubs = {
            name: self.create_publisher(Bool, topic, 10) for name, topic in (
                ('safe', '/receptionist_arm/safety_clear'),
                ('stationary', '/receptionist_arm/base_stationary'),
                ('empty', '/receptionist_arm/gripper_empty'),
                ('facing', '/receptionist/seat_facing_ready'))
        }
        self.create_timer(0.2, self.tick)
    def tick(self):
        for name, publisher in self.pubs.items():
            publisher.publish(Bool(data=(time.monotonic() - self.start > 6.0) if name == 'facing' else True))

def main():
    rclpy.init()
    node = Publisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
