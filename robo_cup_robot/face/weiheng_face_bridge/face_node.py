"""ROS 2 Humble yellow-face bridge, plus a ROS-free standalone preview.

Default Tk backend is intentionally movable: GNOME Wayland does not reliably
allow choosing the physical mini HDMI monitor by SDL index. Drag to mini and F11.
Optional --backend pygame retains index-based fullscreen from V2.
"""
from __future__ import annotations
import argparse
import os
import sys
from .protocol import FACE_TOPIC, TASK_EVENT_TOPIC
from .state_machine import FaceStateMachine


def parse_args():
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        try:
            from rclpy.utilities import remove_ros_args
            argv = remove_ros_args(args=sys.argv)[1:]
        except ImportError:
            argv = argv[:argv.index('--ros-args')]
    p = argparse.ArgumentParser(description='Wei Heng ROS2 yellow face (Tk or SDL)')
    p.add_argument('--preview', action='store_true', help='No ROS required: first-test GIFs in a movable window')
    p.add_argument('--ros', action='store_true', help='Run ROS2 subscribers (default unless --preview)')
    p.add_argument('--list-displays', action='store_true', help='Display diagnostics')
    p.add_argument('--backend', choices=['tk','pygame'], default='tk')
    p.add_argument('--display-index', type=int, default=int(os.environ.get('FACE_DISPLAY_INDEX','1')),
                   help='SDL display index ONLY for optional pygame backend')
    p.add_argument('--fullscreen', action='store_true', help='Use only when already on correct screen')
    p.add_argument('--windowed', action='store_true', help='Keep Tk window movable; do not automatically fullscreen')
    p.add_argument('--reset-position', action='store_true',
                   help='Clear remembered mini-screen position before opening')
    p.add_argument('--expression', choices=['smile','normal','sleep'], default=None)
    return p.parse_args(argv)


def list_displays():
    print('[face] DISPLAY DIAGNOSTICS', flush=True)
    print('  XDG_SESSION_TYPE:', os.getenv('XDG_SESSION_TYPE', '(not set)'), flush=True)
    print('  DISPLAY:', os.getenv('DISPLAY', '(not set)'), flush=True)
    print('  WAYLAND_DISPLAY:', os.getenv('WAYLAND_DISPLAY','(not set)'), flush=True)
    try:
        import tkinter as tk
        root = tk.Tk()
        root.withdraw()
        print('  Tk virtual desktop:', root.winfo_screenwidth(),'x',root.winfo_screenheight(),flush=True)
        root.destroy()
    except Exception as exc:
        print('  Tk unavailable:',repr(exc),flush=True)
    try:
        from .renderer import list_displays as sdl_list
        sdl_list()
    except Exception as exc:
        print('  SDL display enumeration unavailable:',repr(exc),flush=True)
    print('[face] On Wayland, choose Tk preview, drag to mini screen and press F11.',flush=True)


def run_tk(initial, ros_node=None, rclpy=None, fullscreen=False, preview=False,
           windowed=False, reset_position=False):
    from .tk_renderer import TkFaceWindow
    window = TkFaceWindow(initial, fullscreen=fullscreen, preview=preview,
                          windowed=windowed, reset_position=reset_position)
    if ros_node is not None:
        def pump():
            if rclpy.ok():
                rclpy.spin_once(ros_node,timeout_sec=0.0)
                window.set_expression(ros_node.state.expression)
        window.schedule(pump,30)
    # Tk's mainloop can delay KeyboardInterrupt on Linux/XWayland. A signal
    # wakeup pipe plus small GUI poll ensures Ctrl+C actually closes the window.
    from .fast_shutdown import TkSignalShutdown
    with TkSignalShutdown(window):
        window.run()


def run_pygame(initial, ros_node=None, rclpy=None, display_index=1, windowed=False):
    from .renderer import FaceRenderer
    renderer = FaceRenderer(display_index=display_index, windowed=windowed)
    try:
        renderer.set_expression(initial)
        while True:
            if ros_node is not None:
                if not rclpy.ok(): break
                rclpy.spin_once(ros_node,timeout_sec=0.0)
                renderer.set_expression(ros_node.state.expression)
            if not renderer.update(): break
    finally:
        renderer.close()


def main():
    args = parse_args()
    print('[face] Entry point started.',flush=True)
    if args.list_displays:
        list_displays()
        return
    if args.preview:
        initial = args.expression or 'smile'
        print('[face] Preview only; no ROS 2 is needed.',flush=True)
        if args.backend == 'tk':
            run_tk(initial,fullscreen=args.fullscreen,preview=True,
                   windowed=args.windowed,reset_position=args.reset_position)
        else:
            run_pygame(initial,display_index=args.display_index,windowed=args.windowed)
        return

    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String
    except Exception as exc:
        raise SystemExit('[face] Missing ROS2 Humble Python modules: '+str(exc)+
            '\nRun: source /opt/ros/humble/setup.bash; sudo apt install ros-humble-rclpy ros-humble-std-msgs')
    # Retain ros2 launch-generated params and remapping arguments, if any.
    ros_args = ['face_display']
    if '--ros-args' in sys.argv:
        ros_args += sys.argv[sys.argv.index('--ros-args'):]
    rclpy.init(args=ros_args)

    class FaceDisplayNode(Node):
        def __init__(self):
            super().__init__('weiheng_yellow_face_display')
            self.declare_parameter('expression_topic', FACE_TOPIC)
            self.declare_parameter('task_event_topic', TASK_EVENT_TOPIC)
            self.declare_parameter('initial_expression', os.getenv('FACE_INITIAL_EXPRESSION','sleep'))
            self.declare_parameter('backend',args.backend)
            self.declare_parameter('display_index',args.display_index)
            self.state = FaceStateMachine(self.get_parameter('initial_expression').value)
            expression_topic = self.get_parameter('expression_topic').value
            task_event_topic = self.get_parameter('task_event_topic').value
            self.create_subscription(String,expression_topic,self.on_expression,10)
            self.create_subscription(String,task_event_topic,self.on_task_event,10)
            self.get_logger().info(f'Face subscriber {expression_topic}; lifecycle subscriber {task_event_topic}')
            self.get_logger().info(f'Initial expression {self.state.expression}')

        def on_expression(self,msg):
            accepted,detail=self.state.on_expression(msg.data)
            # 1 Dec fix: one log call per severity (rclpy forbids changing severity at one call site)
            if accepted:
                self.get_logger().info(detail)
            else:
                self.get_logger().warn(detail)

        def on_task_event(self,msg):
            accepted,detail=self.state.on_task_event(msg.data)
            if accepted:
                self.get_logger().info(detail)
            else:
                self.get_logger().warn(detail)

    node=None
    try:
        node=FaceDisplayNode()
        backend = node.get_parameter('backend').value
        index = node.get_parameter('display_index').value
        print(f'[face] ROS subscriber active; backend={backend}; ROS_DOMAIN_ID={os.getenv("ROS_DOMAIN_ID","0")}',flush=True)
        if backend == 'tk':
            if os.getenv('FACE_DISPLAY_INDEX'):
                print('[face] NOTE: FACE_DISPLAY_INDEX is ignored by Tk. Drag window to mini and F11.',flush=True)
            run_tk(node.state.expression,node,rclpy,fullscreen=args.fullscreen,preview=False,
                   windowed=args.windowed,reset_position=args.reset_position)
        elif backend == 'pygame':
            run_pygame(node.state.expression,node,rclpy,display_index=int(index),windowed=args.windowed)
        else:
            raise RuntimeError('Unknown ROS backend: '+str(backend))
    except KeyboardInterrupt:
        print('[face] Stopped with Ctrl+C',flush=True)
    finally:
        # This block executes after the Tk window closes, including SIGINT.
        print('[face] Cleaning up ROS 2 face node...', flush=True)
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        print('[face] Face stopped; terminal returned to normal.', flush=True)


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'[face] FATAL: {exc}',file=sys.stderr,flush=True)
        raise
