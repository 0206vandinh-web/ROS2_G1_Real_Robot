"""Private fake Nav2 action server. No Twist, TF, map or hardware publication."""
import time
from .ros_nav_worker import guard,ACTION


def main():
    guard()
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionServer,CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from nav2_msgs.action import NavigateToPose
    rclpy.init();n=Node('g1_prearrival_fake_nav2');group=ReentrantCallbackGroup()
    def execute(h):
        for _ in range(30):
            if h.is_cancel_requested:
                h.canceled();return NavigateToPose.Result()
            time.sleep(.1)
        h.succeed();return NavigateToPose.Result()
    server=ActionServer(n,NavigateToPose,ACTION,execute_callback=execute,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
    ex=MultiThreadedExecutor(num_threads=2);ex.add_node(n)
    try:ex.spin()
    except KeyboardInterrupt:pass
    finally:ex.shutdown();server.destroy();n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
