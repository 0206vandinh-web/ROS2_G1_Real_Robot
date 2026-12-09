"""NavigateToPose client, hard-wired to PRIVATE MOCK action, never /navigate_to_pose."""
import json,math,os,signal,sys,time

ACTION='/g1_prearrival_mock/navigate_to_pose'


def guard():
    if os.environ.get('G1_REAL_NIC') or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='89':raise SystemExit('Private offline ROS domain 89 required')


def main():
    guard()
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from nav2_msgs.action import NavigateToPose
    from action_msgs.msg import GoalStatus
    points=json.loads(sys.argv[1]);stopped=False;handle=None;pending=None
    def interrupt(*_):
        nonlocal stopped
        stopped=True
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
    n=Node('g1_prearrival_nav_client');client=ActionClient(n,NavigateToPose,ACTION)
    def wait(f,seconds,interruptible=True):
        deadline=time.monotonic()+seconds
        while rclpy.ok() and not f.done() and time.monotonic()<deadline and (not stopped or not interruptible):rclpy.spin_once(n,timeout_sec=.05)
        return f.done()
    def cancel():
        nonlocal handle
        if pending is not None and handle is None:
            if not wait(pending,2,False):return 4
            handle=pending.result()
        if handle is None or not handle.accepted:return 3
        result=handle.get_result_async();f=handle.cancel_goal_async()
        if not wait(f,2,False):return 4
        if not wait(result,2,False):return 4
        # A terminal result is necessary; cancellation acceptance is insufficient.
        return 3 if result.result().status==GoalStatus.STATUS_CANCELED else 4
    try:
        deadline=time.monotonic()+10
        while not client.wait_for_server(timeout_sec=.2):
            if stopped:return 3
            if time.monotonic()>deadline:return 2
        for i,(x,y,yaw) in enumerate(points,1):
            if stopped:return 3
            g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=float(x);g.pose.pose.position.y=float(y);g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
            pending=client.send_goal_async(g)
            if not wait(pending,5):return cancel() if stopped else (2 if cancel()==3 else 4)
            handle=pending.result();pending=None
            if not handle.accepted:return 2
            result=handle.get_result_async()
            if not wait(result,180):return cancel() if stopped else (2 if cancel()==3 else 4)
            if result.result().status!=GoalStatus.STATUS_SUCCEEDED:return 3 if result.result().status==GoalStatus.STATUS_CANCELED and stopped else 2
            handle=None;print(json.dumps({'completed':i}),flush=True)
        return 0
    except Exception as e:
        print(str(e),file=sys.stderr,flush=True)
        try:cancel()
        except Exception:pass
        return 4
    finally:n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':raise SystemExit(main())
