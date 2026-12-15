import sys
import time
from pathlib import Path
from collections import Counter

import rosbag2_py
from rclpy.serialization import serialize_message
import bridge

class RecordingBridge(bridge.OdomBridge):
    def __init__(self,c):
        super().__init__(c)
        self.counts = Counter()
        self.deadline = time.monotonic()+90

        target = Path.cwd() / "maps" / (
            "raw_" + time.strftime("%Y%m%d_%H%M%S")
        )
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(
                uri=str(target),storage_id="sqlite3"
            ),
            rosbag2_py.ConverterOptions("cdr","cdr")
        )

        for name,typ in [
            (bridge.ODOM,"nav_msgs/msg/Odometry"),
            (bridge.CLOUD,"sensor_msgs/msg/PointCloud2"),
            (bridge.LOW,"unitree_hg/msg/LowState")
        ]:
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name=name,type=typ,
                    serialization_format="cdr"
                )
            )

        self.create_timer(1.0,self.record_monitor)
        print("RAW RECORDING:",target,flush=True)

    def record(self,name,msg):
        if self.writer is None:
            return
        try:
            self.writer.write(
                name,serialize_message(msg),time.time_ns()
            )
            self.counts[name] += 1
        except Exception as e:
            print("RECORD ERROR:",e,flush=True)
            self.close()

    def on_odom(self,msg):
        self.record(bridge.ODOM,msg)
        super().on_odom(msg)

    def on_cloud(self,msg):
        self.record(bridge.CLOUD,msg)
        super().on_cloud(msg)

    def on_low(self,msg):
        self.record(bridge.LOW,msg)
        super().on_low(msg)

    def record_monitor(self):
        if self.writer is not None:
            print("RAW COUNTS:",dict(self.counts),flush=True)
            if time.monotonic() >= self.deadline:
                self.close()

    def close(self):
        if self.writer is not None:
            self.writer = None
            print("RECORD FINISHED:",dict(self.counts),flush=True)

bridge.OdomBridge = RecordingBridge
sys.exit(bridge.main())
