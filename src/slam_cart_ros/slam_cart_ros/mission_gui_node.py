import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionGuiNode(Node):
    def __init__(self) -> None:
        super().__init__('mission_gui')

        self.declare_parameter('topic', 'mission_mode_cmd')
        topic = self.get_parameter('topic').get_parameter_value().string_value or 'mission_mode_cmd'

        self.pub = self.create_publisher(String, topic, 10)
        self.get_logger().info(f'Mission GUI will publish modes to: {topic}')

    def publish_mode(self, mode: str) -> None:
        msg = String()
        msg.data = str(mode)
        self.pub.publish(msg)
        self.get_logger().info(f'Published mission mode: {mode}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionGuiNode()

    try:
        import tkinter as tk
    except Exception as e:
        node.get_logger().error(f'Failed to import tkinter (GUI not available): {e}')
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        return

    root = tk.Tk()
    root.title('slam_cart Mission')

    frame = tk.Frame(root, padx=12, pady=12)
    frame.pack(fill='both', expand=True)

    label = tk.Label(frame, text='Select destination mode:')
    label.pack(pady=(0, 10))

    def make_button(text: str, mode: str):
        def on_click():
            node.publish_mode(mode)
        btn = tk.Button(frame, text=text, width=16, height=2, command=on_click)
        btn.pack(pady=6)
        return btn

    make_button('Go A', 'A')
    make_button('Go B', 'B')
    make_button('Go A then B', 'A|B')

    def spin_ros():
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:
            pass

    th = threading.Thread(target=spin_ros, daemon=True)
    th.start()

    try:
        root.mainloop()
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
