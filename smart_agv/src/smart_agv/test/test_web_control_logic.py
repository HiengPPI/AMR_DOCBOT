"""Tests require only the Python standard library, not ROS or hardware."""
import unittest
from smart_agv.control_core import Control
from smart_agv.web_control import make_handler
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import json
import math


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.c = Control(lambda: self.now)
        self.sid = 'a' * 32
        self.assertTrue(self.c.arm(self.sid))

    def test_device_activity(self):
        for i in range(11):
            self.now = 1 + i / 10
            self.c.received('IMU')
        self.assertEqual(self.c.status(self.sid)['devices']['IMU']['hz'], 10)
        self.assertFalse(self.c.status(self.sid)['armed'])
        self.now += 1
        self.assertEqual(self.c.status(self.sid)['devices']['IMU']['status'], 'Stale')
        self.c.received('IMU')
        self.assertIsNone(self.c.status(self.sid)['devices']['IMU']['hz'])

    def test_lateral_and_limit(self):
        self.assertTrue(self.c.drive(self.sid, 1, 1, 1, -2))
        v, y, w, _ = self.c.tick()
        self.assertAlmostEqual(math.hypot(v, y), 0.3)
        self.assertEqual(w, -0.5)

    def test_timeout_and_rearm(self):
        self.c.drive(self.sid, 1, 0.1, 0, 0)
        self.now += 0.36
        self.assertEqual(self.c.tick(), (0, 0, 0, []))
        self.assertFalse(self.c.drive(self.sid, 2, 0.1, 0, 0))
        self.assertTrue(self.c.arm(self.sid))

    def test_exclusive_and_sequence(self):
        self.assertFalse(self.c.arm('b' * 32))
        self.assertTrue(self.c.drive(self.sid, 2, 0, 0.2, 0))
        self.assertFalse(self.c.drive(self.sid, 1, 0.2, 0, 0))
        self.assertFalse(self.c.drive(self.sid, 3, float('nan'), 0, 0))

    def test_io_stationary_only(self):
        self.c.drive(self.sid, 1, 0, 0.2, 0)
        self.assertFalse(self.c.output(self.sid, 0, True))
        self.c.drive(self.sid, 2, 0, 0, 0)
        self.assertTrue(self.c.output(self.sid, 0, True))
        self.assertEqual(self.c.tick()[3], [(0, True)])

    def test_stop(self):
        self.c.drive(self.sid, 1, 0, 0.2, 0)
        self.c.stop()
        self.assertEqual(self.c.tick(), (0, 0, 0, []))


class HTTPTests(unittest.TestCase):
    def test_http_flow(self):
        state = Control()
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(state))
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = 'http://127.0.0.1:%d' % server.server_port
        sid = 'a' * 32
        def post(path, key='web', **data):
            req = Request(base + '/api/' + path, data=json.dumps(dict(sid=sid, **data)).encode(), headers={'X-AGV-Client': key, 'Content-Type': 'application/json'})
            with urlopen(req, timeout=2) as r:
                return json.load(r)
        try:
            with urlopen(base) as r:
                self.assertIn(b'Device activity', r.read())
            with self.assertRaises(HTTPError) as e:
                post('status', key='bad')
            self.assertEqual(e.exception.code, 403)
            state.received('LiDAR')
            devices = post('status')['devices']
            self.assertEqual(devices['LiDAR']['status'], 'Active')
            self.assertEqual(devices['IMU']['status'], 'Waiting')
            self.assertTrue(post('arm')['armed'])
            self.assertEqual(post('drive', seq=1, v=0, y=0.2, w=0)['lateral'], 0.2)
            self.assertEqual(post('stop')['lateral'], 0)
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == '__main__':
    unittest.main()
