import sys, types, unittest, importlib.util, math
from pathlib import Path
from unittest.mock import patch
p=Path(__file__).resolve().parents[1] / 'smart_agv' / 'vesc_controll.py'
mods={n:types.ModuleType(n) for n in ['can','rclpy','rclpy.node','rclpy.qos','rclpy.clock','geometry_msgs','geometry_msgs.msg','sensor_msgs','sensor_msgs.msg']}
mods['rclpy.node'].Node=object
mods['rclpy.qos'].qos_profile_sensor_data=None
mods['rclpy.clock'].Clock=mods['rclpy.clock'].ClockType=object
mods['geometry_msgs.msg'].Twist=mods['sensor_msgs.msg'].LaserScan=object
with patch.dict(sys.modules,mods):
 spec=importlib.util.spec_from_file_location('vesc_test',p); m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
def msg(x=0,y=0,z=0): return types.SimpleNamespace(linear=types.SimpleNamespace(x=x,y=y),angular=types.SimpleNamespace(z=z))
def scan(r=1): return types.SimpleNamespace(ranges=[r]*360,angle_increment=math.tau/360,range_min=.1,range_max=10.)
class Tests(unittest.TestCase):
 def setUp(self):
  self.n=m.VESCMecanumNode.__new__(m.VESCMecanumNode); n=self.n
  n.last_input=None;n.last_scan=None;n.scan_clear=False;n.web_ready=False;n.target_rpm={k:0. for k in m.VESC_IDS};n.cmd_rpm=n.target_rpm.copy()
 def test_requires_neutral_and_scan(self):
  n=self.n;n.web_callback(msg(x=.3));self.assertFalse(any(n.target_rpm.values()));n.scan_callback(scan());n.web_callback(msg(x=.3));self.assertFalse(any(n.target_rpm.values()));n.web_callback(msg());n.web_callback(msg(x=.3));self.assertTrue(any(n.target_rpm.values()))
 def test_lateral(self):
  n=self.n;n.scan_callback(scan());n.web_callback(msg());n.web_callback(msg(y=.3));r=n.target_rpm; self.assertLess(r['fl'],0);self.assertGreater(r['fr'],0);self.assertLess(r['rl'],0);self.assertLess(r['rr'],0)
 def test_obstacle_and_rearm(self):
  n=self.n;n.scan_callback(scan());n.web_callback(msg());n.web_callback(msg(x=.3));n.scan_callback(scan(.2));n.web_callback(msg(x=.3));self.assertFalse(any(n.target_rpm.values()));n.scan_callback(scan());n.web_callback(msg(x=.3));self.assertFalse(any(n.target_rpm.values()));n.web_callback(msg());n.web_callback(msg(x=.3));self.assertTrue(any(n.target_rpm.values()))
 def test_stale_scan(self):
  n=self.n;n.scan_callback(scan());n.web_callback(msg());n.last_scan-=1;n.web_callback(msg(x=.3));self.assertFalse(any(n.target_rpm.values()))
 def test_rotation_ros(self):
  n=self.n;n.scan_callback(scan());n.web_callback(msg());n.web_callback(msg(z=.5));r=n.target_rpm;self.assertLess(r['fl'],0);self.assertGreater(r['fr'],0);self.assertGreater(r['rl'],0);self.assertGreater(r['rr'],0)
if __name__ == '__main__': unittest.main()
