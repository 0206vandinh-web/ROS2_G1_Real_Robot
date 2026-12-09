"""Subprocess IPC between API venv and ROS system Python. Private offline Action only."""
import json,os,signal,subprocess,sys
from pathlib import Path


class OfflineNav:
    def __init__(self):
        self.root=Path(__file__).resolve().parents[2]
        self.proc=None;self.completed=0;self.buffer=b''

    def start(self,points):
        if self.proc is not None:raise RuntimeError('offline worker already active')
        if os.environ.get('G1_REAL_NIC') or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='89':raise RuntimeError('isolated offline environment required')
        self.completed=0;self.buffer=b''
        env=dict(os.environ)
        if 'G1_API_ROS_PYTHONPATH' in env:env['PYTHONPATH']=env['G1_API_ROS_PYTHONPATH']
        self.proc=subprocess.Popen(['/usr/bin/python3','-m','integration.g1_robot_api.ros_nav_worker',json.dumps(points,allow_nan=False)],cwd=self.root,env=env,stdout=subprocess.PIPE,stdin=subprocess.DEVNULL,start_new_session=True)
        os.set_blocking(self.proc.stdout.fileno(),False)

    def poll(self):
        if self.proc is None:return None,self.completed
        while True:
            try:b=os.read(self.proc.stdout.fileno(),4096)
            except BlockingIOError:break
            if not b:break
            self.buffer+=b
            while b'\n' in self.buffer:
                line,self.buffer=self.buffer.split(b'\n',1)
                try:
                    v=json.loads(line)
                    if type(v.get('completed')) is int and v['completed']>=self.completed:self.completed=v['completed']
                except (ValueError,TypeError,AttributeError):pass
            if len(self.buffer)>65536:self.buffer=b''
        rc=self.proc.poll()
        if rc is not None:
            self.proc.stdout.close();self.proc=None
        return rc,self.completed

    def cancel(self):
        if self.proc is None:return 3,self.completed
        try:self.proc.send_signal(signal.SIGTERM)
        except ProcessLookupError:pass
        try:self.proc.wait(timeout=7)
        except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        return self.poll()
