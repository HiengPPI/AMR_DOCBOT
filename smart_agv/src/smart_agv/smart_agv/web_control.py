#!/usr/bin/env python3
"""Local Wi-Fi ROS 2 web control. No additional Python web packages required."""
import argparse
import json
import secrets
import threading
import math
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from .control_core import Control, STREAMS


def make_handler(state):
    html=Path(__file__).with_name('index.html').read_bytes()
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup(); self.connection.settimeout(2)
        def log_message(self,*args):
            pass
        def reply(self,code,data,kind='application/json'):
            if kind=='application/json': data=json.dumps(data).encode()
            self.send_response(code)
            self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Referrer-Policy','no-referrer')
            self.send_header('Content-Security-Policy',"default-src 'self'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            try: self.wfile.write(data)
            except (BrokenPipeError,ConnectionResetError): pass
        def do_GET(self):
            if urlsplit(self.path).path=='/': self.reply(200,html,'text/html; charset=utf-8')
            else: self.reply(404,{'error':'not found'})
        def do_POST(self):
            if self.headers.get('X-AGV-Client') != 'web' or self.headers.get('Sec-Fetch-Site') == 'cross-site':
                self.reply(403,{'error':'Request rejected'}); return
            if self.headers.get_content_type() != 'application/json':
                self.reply(415,{'error':'JSON required'}); return
            # Check the browser origin. The client header is not authentication.
            origin=self.headers.get('Origin')
            if origin and (urlsplit(origin).scheme!='http' or urlsplit(origin).netloc!=self.headers.get('Host')):
                self.reply(403,{'error':'Origin rejected'}); return
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=2048: raise ValueError()
                d=json.loads(self.rfile.read(n)); sid=d['sid']
                if not isinstance(sid,str) or not 16<=len(sid)<=80: raise ValueError()
                p=self.path
                if p=='/api/status': ok=True
                elif p=='/api/arm': ok=state.arm(sid)
                elif p=='/api/stop': state.stop(); ok=True
                elif p=='/api/drive':
                    seq=d['seq']; v=d['v']; y=d['y']; w=d['w']
                    if type(seq)!=int or any(type(x) not in (int,float) for x in (v,y,w)): raise ValueError()
                    ok=state.drive(sid,seq,v,y,w)
                elif p=='/api/output':
                    i=d['index']; value=d['value']
                    if type(i)!=int or not 0<=i<4 or type(value)!=bool: raise ValueError()
                    ok=state.output(sid,i,value)
                else: self.reply(404,{'error':'not found'}); return
                self.reply(200 if ok else 409,dict(ok=ok,**state.status(sid)))
            except (ValueError,KeyError,TypeError,OverflowError,AttributeError):
                self.reply(400,{'error':'Invalid request'})
    return Handler


def monitor_devices(node, state):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Float32MultiArray
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    types = {'/scan': LaserScan, '/scan_180': LaserScan, '/imu/data_raw': Imu,
             '/motor/feedback': Float32MultiArray, '/wheel/velocity': Float32MultiArray,
             '/wheel/odom': Odometry}

    def receiver(label):
        def callback(_msg):
            state.received(label)
        return callback

    return [node.create_subscription(types[topic], topic, receiver(label), qos)
            for label, topic in STREAMS.items()]


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile
    from rclpy.duration import Duration
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    import sys
    p=argparse.ArgumentParser()
    p.add_argument('--bind',default='0.0.0.0')
    p.add_argument('--port',type=int,default=8080)
    p.add_argument('--topic',default='/cmd_vel_web')
    args=p.parse_args(remove_ros_args(args=sys.argv)[1:])
    state=Control()
    rclpy.init()
    node=Node('robocam_web_control')
    vel=node.create_publisher(Twist,args.topic,QoSProfile(depth=1, lifespan=Duration(seconds=0.2)))
    outputs=[node.create_publisher(Bool,f'/web_io/do{i}/set',10) for i in range(1,5)]
    def feedback_callback(group,i):
        def cb(msg):
            with state.lock: group[i]=msg.data
        return cb
    subscriptions=monitor_devices(node, state)
    for i in range(4):
        subscriptions.append(node.create_subscription(Bool,f'/web_io/do{i+1}/state',feedback_callback(state.feedback,i),10))
        subscriptions.append(node.create_subscription(Bool,f'/web_io/di{i+1}/state',feedback_callback(state.inputs,i),10))
    def tick():
        with state.lock:
            v,y,w,pending=state.tick()
            msg=Twist(); msg.linear.x=float(v); msg.linear.y=float(y); msg.angular.z=float(w); vel.publish(msg)
            for i,value in pending: outputs[i].publish(Bool(data=value))
    timer=node.create_timer(0.05,tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    server=ThreadingHTTPServer((args.bind,args.port),make_handler(state))
    thread=threading.Thread(target=server.serve_forever,daemon=True); thread.start()
    print(f'\nRoboCAM Smart AGV Web Control\nPort: {args.port}\nAccess: Automatic Wi-Fi connection\nVelocity topic: {args.topic}\nUse hostname -I to find Jetson IP.\n',flush=True)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        state.stop()
        if rclpy.ok(): vel.publish(Twist())
        server.shutdown(); server.server_close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
