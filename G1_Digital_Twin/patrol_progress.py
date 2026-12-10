"""Read-only-to-displays event publisher. Called only after actual executor result."""
import json,math,uuid
from std_msgs.msg import String
class PatrolProgress:
    def __init__(self,node,topic='/patrol/progress',frame='map',real=False):
        self.pub=node.create_publisher(String,topic,10);self.frame=frame;self.state=None;self.run_id=uuid.uuid4().hex;self.source='REAL_EXECUTOR_RESULT' if real else 'OFFLINE_EXECUTOR_RESULT';self.timer=node.create_timer(.5,self._publish)
    def update(self,waypoints,completed,status):
        if type(completed)!=int or not 0<=completed<=len(waypoints):raise ValueError('completed out of range')
        pts=[[float(p[0]),float(p[1])] for p in waypoints]
        if not all(math.isfinite(x) for p in pts for x in p):raise ValueError('bad waypoint')
        if self.state and completed<self.state['completed']:raise ValueError('progress regressed')
        self.state={'frame_id':self.frame,'waypoints':pts,'completed':completed,'total':len(pts),'status':str(status),'run_id':self.run_id,'source':self.source};self._publish()
    def _publish(self):
        if self.state is not None:self.pub.publish(String(data=json.dumps(self.state,allow_nan=False)))
