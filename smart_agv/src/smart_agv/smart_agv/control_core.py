"""Pure Python control state, independent of ROS and HTTP."""
import math
import time
import threading

# Labels and topic names are shared by ROS subscriptions and the dashboard.
STREAMS = {
    'LiDAR': '/scan',
    'Front 180°': '/scan_180',
    'IMU': '/imu/data_raw',
    'VESC': '/motor/feedback',
    'Wheels': '/wheel/velocity',
    'Odometry': '/wheel/odom',
}


class Control:
    def __init__(self, clock=time.monotonic):
        self.clock=clock
        self.lock=threading.RLock()
        self.owner=None
        self.last=0.0
        self.seq=-1
        self.v=self.y=self.w=0.0
        self.timeout=0.35
        self.max_v=0.30
        self.max_w=0.50
        self.requested=[None]*4
        self.feedback=[None]*4
        self.inputs=[None]*4
        self.pending=[]
        self.streams = {}

    def received(self, label):
        with self.lock:
            now = self.clock()
            first, last, count, rate = self.streams.get(label, (now, now, 0, None))
            if now - last >= 1.0:
                first, count, rate = now, 0, None
            elif now - first >= 1.0:
                rate = round(count / (now - first), 1)
                first, count = now, 0
            self.streams[label] = (first, now, count + 1, rate)

    def device_status(self):
        now = self.clock()
        result = {}
        for label, topic in STREAMS.items():
            sample = self.streams.get(label)
            age = now - sample[1] if sample else None
            status = 'Waiting' if age is None else ('Active' if age < 1.0 else 'Stale')
            result[label] = dict(topic=topic, status=status,
                                 age=None if age is None else round(age, 2),
                                 hz=sample[3] if status == 'Active' else None)
        return result

    def _expire(self):
        if self.owner is not None and self.clock()-self.last>self.timeout:
            self.owner=None
            self.pending.clear()
            self.v=self.y=self.w=0.0

    def arm(self, sid):
        with self.lock:
            self._expire()
            if self.owner is not None:
                return False
            self.owner=sid; self.last=self.clock(); self.seq=-1
            self.v=self.y=self.w=0.0
            return True

    def drive(self, sid, seq, v, y, w):
        with self.lock:
            self._expire()
            if self.owner!=sid or seq<=self.seq:
                return False
            if not all(math.isfinite(x) for x in (v,y,w)):
                return False
            self.seq=seq; self.last=self.clock()
            scale=max(1.0, math.hypot(v,y)/self.max_v)
            self.v=v/scale
            self.y=y/scale
            self.w=float(max(-self.max_w,min(self.max_w,w)))
            return True

    def stop(self):
        with self.lock:
            self.owner=None; self.pending.clear(); self.v=self.y=self.w=0.0

    def output(self,sid,index,value):
        with self.lock:
            self._expire()
            if self.owner!=sid or self.v!=0 or self.y!=0 or self.w!=0:
                return False
            self.last=self.clock()
            self.requested[index]=value
            self.pending.append((index,value))
            return True

    def tick(self):
        with self.lock:
            self._expire()
            pending=self.pending if self.owner is not None else []
            self.pending=[]
            return self.v,self.y,self.w,pending

    def status(self,sid):
        with self.lock:
            self._expire()
            return dict(devices=self.device_status(), armed=self.owner==sid, busy=self.owner is not None and self.owner!=sid,
                        linear=self.v, lateral=self.y, angular=self.w, requested=list(self.requested),
                        feedback=list(self.feedback), inputs=list(self.inputs))
