"""Send commands to the mission manager.

    ros2 run warehouse_nav mission goto shelf_A     # one command
    ros2 run warehouse_nav mission                  # interactive prompt
Commands: goto <station> | <station> | pick | place | teleop | stow | cancel | list
"""
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionCli(Node):
    def __init__(self):
        super().__init__('mission_cli')
        self.pub = self.create_publisher(String, 'mission/command', 10)
        self.state = ''
        self.create_subscription(String, 'mission/state', self._on_state, 10)

    def _on_state(self, msg):
        self.state = msg.data

    def send(self, text):
        # wait briefly for the mission manager to be discovered
        for _ in range(30):
            if self.pub.get_subscription_count() > 0:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.pub.get_subscription_count() == 0:
            print('warning: no mission_manager is listening on /mission/command')
        self.pub.publish(String(data=text))
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.1)


def main(args=None):
    argv = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    if '--ros-args' in sys.argv:
        argv = sys.argv[1:sys.argv.index('--ros-args')]
    rclpy.init(args=args)
    node = MissionCli()
    try:
        if argv:
            node.send(' '.join(argv))
            return
        spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spinner.start()
        print(__doc__)
        while True:
            try:
                line = input('mission> ').strip()
            except EOFError:
                break
            if line in ('q', 'quit', 'exit'):
                break
            if line == 'state':
                print(node.state or '(no state received yet)')
            elif line:
                node.pub.publish(String(data=line))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
