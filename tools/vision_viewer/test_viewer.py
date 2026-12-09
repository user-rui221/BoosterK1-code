import json
import threading
import time
import unittest
import urllib.request
from http.server import ThreadingHTTPServer
from viewer import (
    Frames,
    classify_vision_obstacles,
    decode_raw_image,
    extract_depth_obstacles,
    handler_for,
    parse_loco_req,
    parse_player_decision,
)


class ViewerTests(unittest.TestCase):
    def test_match_uses_detection_frame(self):
        f = Frames()
        f.add_image(1, b'old')
        f.add_image(2, b'new')
        f.add_detection(1, [{'label': 'LCross'}])
        self.assertEqual(f.snapshot()['stamp'], 1)
        self.assertEqual(len(f.snapshot()['objects']), 1)

    def test_mismatch_and_stale_hide_boxes(self):
        f = Frames()
        f.add_image(1, b'jpeg')
        f.add_detection(3, [{}])
        self.assertEqual(f.snapshot()['objects'], [])
        f = Frames()
        f.add_image(1, b'jpeg')
        f.add_detection(1, [{}])
        t, o, r = f.detection
        f.detection = (t, o, r - 3)
        self.assertEqual(f.snapshot()['objects'], [])
        self.assertIn('中断', f.snapshot()['status'])

    def test_clock_reset(self):
        f = Frames()
        f.add_image(100, b'old')
        f.add_detection(100, [{}])
        f.add_image(1, b'new')
        self.assertIsNone(f.detection)
        self.assertEqual(len(f.images), 1)
        f.add_detection(100, [{}])
        f.add_detection(1, [{}])
        self.assertEqual(len(f.images), 0)

    def test_http_readonly(self):
        server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(Frames(), {}))
        t = threading.Thread(target=server.serve_forever)
        t.start()
        try:
            root = 'http://127.0.0.1:' + str(server.server_port)
            with urllib.request.urlopen(root + '/') as r:
                self.assertIn(b'<canvas', r.read())
            with urllib.request.urlopen(root + '/api/frame') as r:
                payload = json.load(r)
                self.assertEqual('等待相机', payload['status'])
                self.assertIn('robot_state', payload)
                self.assertIn('obstacles', payload)
                self.assertIn('timeline', payload)
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(urllib.request.Request(root + '/', data=b'x'))
            self.assertEqual(e.exception.code, 501)
        finally:
            server.shutdown()
            server.server_close()
            t.join()

    def test_decode_raw_nv12(self):
        class Msg:
            width = 4
            height = 4
            step = 4
            encoding = 'nv12'
            data = bytes([128] * 24)

        try:
            import cv2
            import numpy as np
        except ImportError:
            class FakeNp:
                uint8 = 'uint8'

                @staticmethod
                def frombuffer(data, dtype):
                    class Buf:
                        def __init__(self, b):
                            self.b = b
                            self.size = len(b)

                        def __getitem__(self, item):
                            return self

                        def reshape(self, shape):
                            class Arr:
                                def __getitem__(self, s):
                                    return shape

                            return Arr()

                    return Buf(data)

            class FakeCv2:
                COLOR_YUV2BGR_NV12 = 90

                @staticmethod
                def cvtColor(arr, code):
                    return ('bgr', arr, code)

            self.assertEqual(decode_raw_image(Msg(), None, FakeCv2(), FakeNp()), ('bgr', (6, 4), 90))
            bad = Msg()
            bad.data = bytes([128] * 10)
            with self.assertRaises(ValueError):
                decode_raw_image(bad, None, FakeCv2(), FakeNp())
            return

        bgr = decode_raw_image(Msg(), None, cv2, np)
        self.assertEqual(bgr.shape, (4, 4, 3))
        self.assertEqual(bgr.dtype, np.uint8)
        bad = Msg()
        bad.data = bytes([128] * 10)
        with self.assertRaises(ValueError):
            decode_raw_image(bad, None, cv2, np)

    def test_classify_vision_obstacles(self):
        objs = [
            {'label': 'Ball', 'confidence': 95.0, 'projection': [0.45, 0.0, 0.0]},
            {'label': 'Person', 'confidence': 80.0, 'projection': [1.2, 0.2, 0.0]},
            {'label': 'Opponent', 'confidence': 70.0, 'projection': [1.4, -0.9, 0.0]},
            {'label': 'Person', 'confidence': 20.0, 'projection': [1.2, 0.0, 0.0]},
            {'label': 'Person', 'confidence': 85.0, 'projection': [3.0, 0.0, 0.0]},
            {'label': 'Person', 'confidence': 85.0, 'projection': [0.1, 0.0, 0.0]},
        ]
        res = classify_vision_obstacles(objs, include_person=True, min_conf=35.0, detect_dist=2.0, corridor_half_width=0.55)
        self.assertIsNone(res[0]['obstacle_kind'])
        self.assertEqual(res[1]['obstacle_kind'], 'blocking')
        self.assertEqual(res[2]['obstacle_kind'], 'valid')
        self.assertEqual(res[3]['obstacle_kind'], 'ignored')
        self.assertEqual(res[3]['obstacle_reason'], '置信度低')
        self.assertEqual(res[4]['obstacle_kind'], 'ignored')
        self.assertEqual(res[4]['obstacle_reason'], '超出范围')
        self.assertEqual(res[5]['obstacle_kind'], 'ignored')
        self.assertEqual(res[5]['obstacle_reason'], '后方/过近')

        res_no_person = classify_vision_obstacles(objs, include_person=False)
        self.assertEqual(res_no_person[1]['obstacle_kind'], 'ignored')
        self.assertEqual(res_no_person[2]['obstacle_kind'], 'valid')

    def test_extract_depth_obstacles_and_ball_exclusion(self):
        # 5x5 grid: resolution 0.4 m, origin x=0.0, y=-1.0
        # Cell (i, j) center = (0 + (i+0.5)*0.4, -1.0 + (j+0.5)*0.4)
        data = [0] * 25
        # (i=1, j=2) -> x=0.6, y=0.0 (near ball -> excluded)
        data[2 * 5 + 1] = 80
        # (i=3, j=2) -> x=1.4, y=0.0 (8 points -> blocking)
        data[2 * 5 + 3] = 80
        # (i=3, j=0) -> x=1.4, y=-0.8 (6 points -> valid non-blocking)
        data[0 * 5 + 3] = 60
        # (i=2, j=2) -> x=1.0, y=0.0 (30 -> 3 pts < 5 -> ignored)
        data[2 * 5 + 2] = 30

        cells = extract_depth_obstacles(
            5, 5, 0.4, 0.0, -1.0, data,
            depth_min_points=5.0, detect_dist=2.0, corridor_half_width=0.55,
            ball_xy=(0.55, 0.02), ball_exclude_radius=0.25,
        )
        self.assertEqual(len(cells), 2)
        blocking = [c for c in cells if c['blocking']]
        valid = [c for c in cells if not c['blocking']]
        self.assertEqual(len(blocking), 1)
        self.assertAlmostEqual(blocking[0]['x'], 1.4)
        self.assertEqual(len(valid), 1)
        self.assertAlmostEqual(valid[0]['y'], -0.8)

    def test_parse_decision_and_loco_req(self):
        d1 = parse_player_decision('dribble-adjust-right')
        self.assertEqual(d1['mode'], 'dribble')
        self.assertEqual(d1['decision'], 'adjust')
        self.assertEqual(d1['avoid_side'], 'right')
        self.assertEqual(d1['label_zh'], '绕球调整')

        d2 = parse_player_decision('striker-kick')
        self.assertEqual(d2['mode'], 'striker')
        self.assertEqual(d2['decision'], 'kick')
        self.assertEqual(d2['avoid_side'], 'none')

        d3 = parse_player_decision('dribble-turn_to_avoid-right')
        self.assertEqual(d3['decision'], 'turn_to_avoid')
        self.assertEqual(d3['avoid_side'], 'right')
        self.assertEqual(d3['label_zh'], '转向避障')

        d4 = parse_player_decision('dribble-walk_avoid-right')
        self.assertEqual(d4['decision'], 'walk_avoid')
        self.assertEqual(d4['avoid_side'], 'right')
        self.assertEqual(d4['label_zh'], '斜向直走')

        d5 = parse_player_decision('dribble-turn_back-right')
        self.assertEqual(d5['decision'], 'turn_back')
        self.assertEqual(d5['avoid_side'], 'right')
        self.assertEqual(d5['label_zh'], '转弯回正')

        m = parse_loco_req('{"api_id": 2001}', '{"vx": 0.15, "vy": -0.35, "vyaw": 0.0}')
        self.assertEqual(m, {'kind': 'move', 'vx': 0.15, 'vy': -0.35, 'vyaw': 0.0})
        m_alt = parse_loco_req('{"api_id": 2001}', '{"vx": 0.3, "vy": 0.0, "vtheta": 0.2}')
        self.assertEqual(m_alt['vyaw'], 0.2)
        h = parse_loco_req('{"api_id": 2004}', '{"pitch": 0.2, "yaw": -0.1}')
        self.assertEqual(h, {'kind': 'head', 'pitch': 0.2, 'yaw': -0.1})
        vk = parse_loco_req('{"api_id": 2038}', '{"start": true}')
        self.assertEqual(vk, {'kind': 'visual_kick', 'start': True})
        self.assertEqual(parse_loco_req('bad json', '{'), {})

    def test_frames_state_timeline_and_stale_handling(self):
        f = Frames()
        f.add_image(10.0, b'jpg')
        f.add_detection(10.0, [
            {'label': 'Ball', 'confidence': 90.0, 'box': [0, 0, 10, 10], 'position': [0.5, 0, 0], 'projection': [0.5, 0.0, 0.0]},
            {'label': 'Person', 'confidence': 85.0, 'box': [20, 20, 40, 80], 'position': [1.3, 0.1, 0], 'projection': [1.3, 0.1, 0.0]},
        ])
        f.update_game_state('PLAY', 'NONE')
        f.update_decision('dribble-adjust-right')
        f.update_loco_req('{"api_id": 2001}', '{"vx": 0.15, "vy": -0.35, "vyaw": 0.0}')
        f.update_pose(0.2, -0.1, 0.1)

        snap = f.snapshot()
        self.assertEqual(snap['obstacles']['vision_valid_count'], 1)
        self.assertEqual(snap['obstacles']['vision_blocking_count'], 1)
        self.assertEqual(snap['robot_state']['game_state'], 'PLAY')
        self.assertEqual(snap['robot_state']['decision']['avoid_side'], 'right')
        self.assertEqual(snap['robot_state']['move']['vx'], 0.15)
        self.assertGreaterEqual(len(snap['timeline']), 1)
        self.assertEqual(snap['timeline'][0]['vision_blocking'], 1)

        # Simulate stale decision & move > 2s
        with f.lock:
            f.decision_received = time.monotonic() - 3.0
            f.move_received = time.monotonic() - 3.0
        snap_stale = f.snapshot()
        self.assertEqual(snap_stale['robot_state']['decision']['decision'], '')
        self.assertIsNone(snap_stale['robot_state']['move'])


if __name__ == '__main__':
    unittest.main()
