#!/usr/bin/env python3
"""Read-only ROS camera/detection, valid obstacle, and robot state viewer. No publishers or control endpoints."""
import argparse
import base64
import errno
import math
import sys
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time

DEFAULT_OBSTACLE_PARAMS = {
    'include_person': True,
    'vision_min_conf': 35.0,
    'depth_min_points': 5.0,
    'detect_dist': 2.0,
    'corridor_half_width': 0.55,
    'ball_exclude_radius': 0.25,
}

DECISION_LABELS_ZH = {
    'find': '找球/无球',
    'chase': '追球',
    'adjust': '绕球调整',
    'dribble': '前向带球',
    'push_avoid': '斜推避障',
    'walk_forward': '基准直走',
    'realign': '航向回正',
    'turn_to_avoid': '转向避障',
    'walk_avoid': '斜向直走',
    'turn_back': '转弯回正',
    'backup': '后退调整',
    'sidestep_left': '紧急左移',
    'sidestep_right': '紧急右移',
    'kick': '踢球',
    'cross': '横传',
    'assist': '策应',
    'auto_visual_kick': 'RL视觉踢球',
    'retreat': '回防',
}

GAME_STATE_MAP = {
    0: 'INITIAL',
    1: 'READY',
    2: 'SET',
    3: 'PLAY',
    4: 'END',
}

GAME_SUB_STATE_MAP = {
    0: 'NONE',
    3: 'TIMEOUT',
}


def _finite_float(val, default=None):
    try:
        f = float(val)
    except (TypeError, ValueError):
        return default
    return f if math.isfinite(f) else default


def classify_vision_obstacles(
    objects,
    include_person=True,
    min_conf=35.0,
    detect_dist=2.0,
    corridor_half_width=0.55,
):
    """Annotate detection dicts with DribbleAvoidDecide obstacle validity & frontal blocking status."""
    annotated = []
    for obj in objects:
        item = dict(obj)
        label = item.get('label', '')
        if label not in ('Person', 'Opponent'):
            item['obstacle_kind'] = None
            item['obstacle_reason'] = ''
            annotated.append(item)
            continue

        if label == 'Person' and not include_person:
            item['obstacle_kind'] = 'ignored'
            item['obstacle_reason'] = '未启用Person'
            annotated.append(item)
            continue

        conf = _finite_float(item.get('confidence'))
        if conf is None or conf < min_conf:
            item['obstacle_kind'] = 'ignored'
            item['obstacle_reason'] = '置信度低'
            annotated.append(item)
            continue

        proj = item.get('projection') or []
        x = _finite_float(proj[0]) if len(proj) >= 1 else None
        y = _finite_float(proj[1]) if len(proj) >= 2 else None
        if x is None or y is None:
            item['obstacle_kind'] = 'ignored'
            item['obstacle_reason'] = '坐标无效'
            annotated.append(item)
            continue

        if x <= 0.15:
            item['obstacle_kind'] = 'ignored'
            item['obstacle_reason'] = '后方/过近'
        elif math.hypot(x, y) > detect_dist + 0.5:
            item['obstacle_kind'] = 'ignored'
            item['obstacle_reason'] = '超出范围'
        elif 0.20 <= x <= detect_dist and abs(y) <= corridor_half_width:
            item['obstacle_kind'] = 'blocking'
            item['obstacle_reason'] = '正前阻挡'
        else:
            item['obstacle_kind'] = 'valid'
            item['obstacle_reason'] = '有效障碍'

        annotated.append(item)
    return annotated


def extract_depth_obstacles(
    width,
    height,
    resolution,
    origin_x,
    origin_y,
    data,
    depth_min_points=5.0,
    detect_dist=2.0,
    corridor_half_width=0.55,
    ball_xy=None,
    ball_exclude_radius=0.25,
):
    """Extract valid & blocking depth cells from brain_node OccupancyGrid (occupancy = min(100, pts * 10))."""
    if width <= 0 or height <= 0 or resolution <= 0 or not data:
        return []
    min_occ = min(100.0, float(depth_min_points) * 10.0)
    limit = min(len(data), int(width) * int(height))
    cells = []
    for idx in range(limit):
        val = data[idx]
        if val is None or val < min_occ:
            continue
        j = idx // width
        i = idx % width
        x = origin_x + (i + 0.5) * resolution
        y = origin_y + (j + 0.5) * resolution
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if x <= 0.15 or math.hypot(x, y) > detect_dist + 0.5:
            continue
        if ball_xy is not None and math.hypot(x - ball_xy[0], y - ball_xy[1]) < ball_exclude_radius:
            continue
        blocking = (0.20 <= x <= detect_dist and abs(y) <= corridor_half_width)
        cells.append({
            'x': round(x, 3),
            'y': round(y, 3),
            'points': round(float(val) / 10.0, 1),
            'blocking': blocking,
        })
    return cells


def parse_player_decision(raw):
    text = (raw or '').strip()
    if not text:
        return {'raw': '', 'mode': '', 'decision': '', 'avoid_side': 'none', 'label_zh': '—'}
    if text.startswith('dribble-'):
        parts = text.split('-', 2)
        decision = parts[1] if len(parts) > 1 else ''
        side = parts[2] if len(parts) > 2 else 'none'
        return {
            'raw': text,
            'mode': 'dribble',
            'decision': decision,
            'avoid_side': side,
            'label_zh': DECISION_LABELS_ZH.get(decision, decision or '—'),
        }
    if '-' in text:
        mode, decision = text.split('-', 1)
        return {
            'raw': text,
            'mode': mode,
            'decision': decision,
            'avoid_side': 'none',
            'label_zh': DECISION_LABELS_ZH.get(decision, decision or '—'),
        }
    return {
        'raw': text,
        'mode': 'unknown',
        'decision': text,
        'avoid_side': 'none',
        'label_zh': DECISION_LABELS_ZH.get(text, text),
    }


def parse_loco_req(header_str, body_str):
    try:
        header = json.loads(header_str or '{}')
        body = json.loads(body_str or '{}') if body_str else {}
    except (TypeError, ValueError):
        return {}
    if not isinstance(header, dict) or not isinstance(body, dict):
        return {}
    api_id = header.get('api_id')
    if api_id == 2001:
        vx = _finite_float(body.get('vx', 0.0), 0.0)
        vy = _finite_float(body.get('vy', 0.0), 0.0)
        vyaw = _finite_float(body.get('vyaw', body.get('vtheta', 0.0)), 0.0)
        return {'kind': 'move', 'vx': round(vx, 3), 'vy': round(vy, 3), 'vyaw': round(vyaw, 3)}
    if api_id == 2004:
        pitch = _finite_float(body.get('pitch', 0.0), 0.0)
        yaw = _finite_float(body.get('yaw', 0.0), 0.0)
        return {'kind': 'head', 'pitch': round(pitch, 3), 'yaw': round(yaw, 3)}
    if api_id == 2038:
        return {'kind': 'visual_kick', 'start': bool(body.get('start', False))}
    if api_id == 2000:
        mode = body.get('mode')
        return {'kind': 'mode', 'mode': int(mode) if isinstance(mode, (int, float)) else mode}
    return {}


class Frames:
    def __init__(self, tolerance=.10, obstacle_params=None):
        self.lock = threading.Lock()
        self.images = deque(maxlen=90)
        self.detection = None
        self.tolerance = tolerance
        self.last_image_stamp = None
        self.last_detection_stamp = None
        self.error = ''
        self.obstacle_params = dict(DEFAULT_OBSTACLE_PARAMS)
        if obstacle_params:
            self.obstacle_params.update(obstacle_params)

        self.game_state = ''
        self.game_sub_state = ''
        self.game_received = None

        self.decision = parse_player_decision('')
        self.decision_received = None

        self.move = None
        self.move_received = None

        self.head = None
        self.head_received = None

        self.visual_kick = None
        self.robot_mode = None

        self.pose = None
        self.pose_received = None

        self.depth_grid = None
        self.depth_received = None

        self.timeline = deque(maxlen=120)
        self._last_sig = None
        self._last_timeline_mono = 0.0

    def _fresh_vision_objects(self, now):
        if not self.detection:
            return []
        _, objects, received = self.detection
        if now - received > 2:
            return []
        p = self.obstacle_params
        return classify_vision_obstacles(
            objects,
            include_person=p['include_person'],
            min_conf=p['vision_min_conf'],
            detect_dist=p['detect_dist'],
            corridor_half_width=p['corridor_half_width'],
        )

    def _fresh_ball_xy(self, objects):
        best_conf = -1.0
        best_xy = None
        for obj in objects:
            if obj.get('label') != 'Ball':
                continue
            proj = obj.get('projection') or []
            x = _finite_float(proj[0]) if len(proj) >= 1 else None
            y = _finite_float(proj[1]) if len(proj) >= 2 else None
            conf = _finite_float(obj.get('confidence'), 0.0)
            if x is not None and y is not None and conf >= best_conf:
                best_conf = conf
                best_xy = (round(x, 3), round(y, 3))
        return best_xy

    def _fresh_depth_cells(self, now, ball_xy):
        if not self.depth_grid or self.depth_received is None or (now - self.depth_received > 2):
            return []
        p = self.obstacle_params
        g = self.depth_grid
        return extract_depth_obstacles(
            g['width'],
            g['height'],
            g['resolution'],
            g['origin_x'],
            g['origin_y'],
            g['data'],
            depth_min_points=p['depth_min_points'],
            detect_dist=p['detect_dist'],
            corridor_half_width=p['corridor_half_width'],
            ball_xy=ball_xy,
            ball_exclude_radius=p['ball_exclude_radius'],
        )

    def _record_timeline(self, now):
        vision_objs = self._fresh_vision_objects(now)
        ball_xy = self._fresh_ball_xy(vision_objs)
        depth_cells = self._fresh_depth_cells(now, ball_xy)

        v_valid = sum(1 for o in vision_objs if o.get('obstacle_kind') in ('valid', 'blocking'))
        v_block = sum(1 for o in vision_objs if o.get('obstacle_kind') == 'blocking')
        d_valid = len(depth_cells)
        d_block = sum(1 for c in depth_cells if c['blocking'])

        g_state = self.game_state if (self.game_received is not None and now - self.game_received <= 2) else ''
        dec = self.decision if (self.decision_received is not None and now - self.decision_received <= 2) else parse_player_decision('')
        mv = self.move if (self.move is not None and self.move_received is not None and now - self.move_received <= 2) else {'vx': 0.0, 'vy': 0.0, 'vyaw': 0.0}

        sig = (
            g_state,
            dec['decision'],
            dec['avoid_side'],
            round(mv['vx'], 2),
            round(mv['vy'], 2),
            round(mv['vyaw'], 2),
            v_block > 0,
            d_block > 0,
            v_valid > 0,
            d_valid > 0,
        )
        if sig == self._last_sig and (now - self._last_timeline_mono) < 0.5:
            return
        self._last_sig = sig
        self._last_timeline_mono = now
        self.timeline.append({
            'wall_time': time.strftime('%H:%M:%S', time.localtime()) + f'.{int((time.time() % 1) * 10)}',
            'game_state': g_state or '—',
            'decision': dec['decision'] or '—',
            'label_zh': dec['label_zh'],
            'avoid_side': dec['avoid_side'],
            'vx': round(mv['vx'], 2),
            'vy': round(mv['vy'], 2),
            'vyaw': round(mv['vyaw'], 2),
            'vision_valid': v_valid,
            'vision_blocking': v_block,
            'depth_valid': d_valid,
            'depth_blocking': d_block,
        })

    def add_image(self, stamp, jpeg):
        with self.lock:
            if self.last_image_stamp is not None and stamp < self.last_image_stamp - 1:
                self.images.clear()
                self.detection = None
                self.last_detection_stamp = None
            self.last_image_stamp = stamp
            self.images.append((stamp, jpeg, time.monotonic()))
            self.error = ''

    def add_detection(self, stamp, objects):
        with self.lock:
            if self.last_detection_stamp is not None and stamp < self.last_detection_stamp - 1:
                self.images.clear()
            self.last_detection_stamp = stamp
            now = time.monotonic()
            self.detection = (stamp, objects, now)
            self._record_timeline(now)

    def update_decision(self, raw):
        with self.lock:
            now = time.monotonic()
            self.decision = parse_player_decision(raw)
            self.decision_received = now
            self._record_timeline(now)

    def update_game_state(self, state_name, sub_state_name=''):
        with self.lock:
            now = time.monotonic()
            self.game_state = state_name or ''
            self.game_sub_state = sub_state_name or ''
            self.game_received = now
            self._record_timeline(now)

    def update_loco_req(self, header_str, body_str):
        parsed = parse_loco_req(header_str, body_str)
        if not parsed:
            return
        with self.lock:
            now = time.monotonic()
            kind = parsed['kind']
            if kind == 'move':
                self.move = {'vx': parsed['vx'], 'vy': parsed['vy'], 'vyaw': parsed['vyaw']}
                self.move_received = now
                self._record_timeline(now)
            elif kind == 'head':
                self.head = {'pitch': parsed['pitch'], 'yaw': parsed['yaw']}
                self.head_received = now
            elif kind == 'visual_kick':
                self.visual_kick = parsed['start']
            elif kind == 'mode':
                self.robot_mode = parsed['mode']

    def update_pose(self, x, y, theta):
        xf, yf, tf = _finite_float(x), _finite_float(y), _finite_float(theta)
        if xf is None or yf is None or tf is None:
            return
        with self.lock:
            self.pose = {'x': round(xf, 3), 'y': round(yf, 3), 'theta': round(tf, 3)}
            self.pose_received = time.monotonic()

    def update_depth_grid(self, width, height, resolution, origin_x, origin_y, data):
        with self.lock:
            now = time.monotonic()
            self.depth_grid = {
                'width': int(width),
                'height': int(height),
                'resolution': float(resolution),
                'origin_x': float(origin_x),
                'origin_y': float(origin_y),
                'data': list(data),
            }
            self.depth_received = now
            self._record_timeline(now)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            p = self.obstacle_params
            out = {
                'image': None,
                'objects': [],
                'status': '等待相机',
                'error': self.error,
                'image_age': None,
                'detection_age': None,
                'delta_ms': None,
            }

            ball_xy = None
            v_valid = 0
            v_block = 0

            if self.images:
                frame = self.images[-1]
                out['image_age'] = round(now - frame[2], 2)
                out['status'] = '等待检测：仅显示原图'
                if self.detection:
                    stamp, objects, received = self.detection
                    age = now - received
                    out['detection_age'] = round(age, 2)
                    match = min(self.images, key=lambda f: abs(f[0] - stamp))
                    delta = match[0] - stamp
                    out['delta_ms'] = round(delta * 1000, 2)
                    if age > 2:
                        out['status'] = '检测已中断：隐藏旧框'
                    elif abs(delta) > self.tolerance:
                        out['status'] = '图像与检测时间不匹配：隐藏检测框'
                    else:
                        frame = match
                        annotated = classify_vision_obstacles(
                            objects,
                            include_person=p['include_person'],
                            min_conf=p['vision_min_conf'],
                            detect_dist=p['detect_dist'],
                            corridor_half_width=p['corridor_half_width'],
                        )
                        out['objects'] = annotated
                        ball_xy = self._fresh_ball_xy(annotated)
                        v_valid = sum(1 for o in annotated if o.get('obstacle_kind') in ('valid', 'blocking'))
                        v_block = sum(1 for o in annotated if o.get('obstacle_kind') == 'blocking')
                        out['status'] = '检测与图像已匹配' if annotated else '已匹配：本帧无检测目标'
                if out['image_age'] > 2:
                    out['status'] = '相机已中断：显示最后画面'
                    out['objects'] = []
                    ball_xy = None
                    v_valid = 0
                    v_block = 0
                out['image'] = base64.b64encode(frame[1]).decode('ascii')
                out['stamp'] = frame[0]
                out['display_age'] = round(now - frame[2], 2)
            elif self.detection:
                # Even without camera image, keep fresh ball/vision obstacle stats available for radar & state panel
                _, _, received = self.detection
                out['detection_age'] = round(now - received, 2)
                fresh = self._fresh_vision_objects(now)
                ball_xy = self._fresh_ball_xy(fresh)
                v_valid = sum(1 for o in fresh if o.get('obstacle_kind') in ('valid', 'blocking'))
                v_block = sum(1 for o in fresh if o.get('obstacle_kind') == 'blocking')

            depth_age = round(now - self.depth_received, 2) if self.depth_received is not None else None
            depth_cells = self._fresh_depth_cells(now, ball_xy)
            d_valid = len(depth_cells)
            d_block = sum(1 for c in depth_cells if c['blocking'])

            out['obstacles'] = {
                'vision_valid_count': v_valid,
                'vision_blocking_count': v_block,
                'depth_valid_count': d_valid,
                'depth_blocking_count': d_block,
                'depth_age': depth_age,
                'depth_cells': depth_cells,
                'ball': list(ball_xy) if ball_xy is not None else None,
                'params': dict(p),
            }

            game_age = round(now - self.game_received, 2) if self.game_received is not None else None
            dec_age = round(now - self.decision_received, 2) if self.decision_received is not None else None
            move_age = round(now - self.move_received, 2) if self.move_received is not None else None
            head_age = round(now - self.head_received, 2) if self.head_received is not None else None
            pose_age = round(now - self.pose_received, 2) if self.pose_received is not None else None

            out['robot_state'] = {
                'game_state': self.game_state if (game_age is not None and game_age <= 2) else '',
                'game_sub_state': self.game_sub_state if (game_age is not None and game_age <= 2) else '',
                'game_age': game_age,
                'decision': self.decision if (dec_age is not None and dec_age <= 2) else parse_player_decision(''),
                'decision_age': dec_age,
                'move': self.move if (move_age is not None and move_age <= 2) else None,
                'move_age': move_age,
                'head': self.head if (head_age is not None and head_age <= 2) else None,
                'head_age': head_age,
                'visual_kick': self.visual_kick,
                'robot_mode': self.robot_mode,
                'pose': self.pose if (pose_age is not None and pose_age <= 2) else None,
                'pose_age': pose_age,
            }
            out['timeline'] = list(reversed(list(self.timeline)[-60:]))
            return out


def handler_for(frames, config):
    page = Path(__file__).with_name('index.html').read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/':
                body, mime = page, 'text/html; charset=utf-8'
            elif self.path == '/api/frame':
                body = json.dumps(dict(frames.snapshot(), config=config), allow_nan=False).encode()
                mime = 'application/json'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *args):
            pass

    return Handler


def decode_raw_image(msg, bridge, cv2, np):
    if getattr(msg, 'encoding', '').lower() == 'nv12':
        rows = msg.height * 3 // 2
        step = getattr(msg, 'step', 0) or msg.width
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if buf.size < rows * step:
            raise ValueError(f'NV12 图像数据不足: {buf.size} < {rows * step}')
        nv12 = buf[:rows * step].reshape((rows, step))[:, :msg.width]
        return cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12)
    return bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=18081)
    parser.add_argument('--robot-name', default='', help='Optional robot_name suffix for detection/loco/pose topics')
    parser.add_argument('--image-topic', default='/rgbd_camera/rgb/image_compressed')
    parser.add_argument('--detection-topic', default=None)
    parser.add_argument('--decision-topic', default='/booster_soccer/player_decision')
    parser.add_argument('--game-controller-topic', default='/booster_soccer/game_controller')
    parser.add_argument('--loco-topic', default=None)
    parser.add_argument('--pose-topic', default=None)
    parser.add_argument('--obstacle-grid-topic', default='/booster_soccer/visualization_obstacle_grid')
    parser.add_argument('--raw', action='store_true', help='Subscribe sensor_msgs/Image instead of CompressedImage')
    parser.add_argument('--max-delta-ms', type=float, default=100)
    parser.add_argument('--vision-min-conf', type=float, default=35.0)
    parser.add_argument('--depth-min-points', type=float, default=5.0)
    parser.add_argument('--detect-dist', type=float, default=2.0)
    parser.add_argument('--corridor-half-width', type=float, default=0.55)
    parser.add_argument('--ball-exclude-radius', type=float, default=0.25)
    parser.add_argument('--no-include-person', action='store_true')
    args = parser.parse_args()
    if args.max_delta_ms < 0:
        parser.error('--max-delta-ms must be nonnegative')

    suffix = f'/{args.robot_name}' if args.robot_name else ''
    detection_topic = args.detection_topic or f'/booster_soccer/detection{suffix}'
    loco_topic = args.loco_topic or (f'/LocoApiTopic{suffix}Req' if suffix else '/LocoApiTopicReq')
    pose_topic = args.pose_topic or f'/booster_soccer/robot_pose{suffix}'

    obstacle_params = {
        'include_person': not args.no_include_person,
        'vision_min_conf': args.vision_min_conf,
        'depth_min_points': args.depth_min_points,
        'detect_dist': args.detect_dist,
        'corridor_half_width': args.corridor_half_width,
        'ball_exclude_radius': args.ball_exclude_radius,
    }

    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CompressedImage
    from std_msgs.msg import String
    from geometry_msgs.msg import Pose2D
    from nav_msgs.msg import OccupancyGrid
    from vision_interface.msg import Detections

    frames = Frames(args.max_delta_ms / 1000, obstacle_params=obstacle_params)
    rclpy.init()
    node = rclpy.create_node('browser_vision_viewer')
    bridge = None
    if args.raw:
        from cv_bridge import CvBridge
        bridge = CvBridge()

    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def image_cb(msg):
        try:
            img = decode_raw_image(msg, bridge, cv2, np) if bridge else cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                raise ValueError('图像解码失败')
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise ValueError('JPEG编码失败')
            frames.add_image(stamp(msg), jpg.tobytes())
        except Exception as exc:
            with frames.lock:
                frames.error = str(exc)

    def finite(values):
        return [float(x) if math.isfinite(float(x)) else None for x in values]

    def detection_cb(msg):
        objects = [
            {
                'label': x.label,
                'confidence': finite([x.confidence])[0],
                'box': [x.xmin, x.ymin, x.xmax, x.ymax],
                'position': finite(x.position),
                'projection': finite(x.position_projection),
            }
            for x in msg.detected_objects
        ]
        frames.add_detection(stamp(msg), objects)

    def decision_cb(msg):
        frames.update_decision(msg.data)

    def pose_cb(msg):
        frames.update_pose(msg.x, msg.y, msg.theta)

    def grid_cb(msg):
        frames.update_depth_grid(
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y,
            msg.data,
        )

    node.create_subscription(Image if args.raw else CompressedImage, args.image_topic, image_cb, qos_profile_sensor_data)
    node.create_subscription(Detections, detection_topic, detection_cb, qos_profile_sensor_data)
    node.create_subscription(String, args.decision_topic, decision_cb, 10)
    node.create_subscription(Pose2D, pose_topic, pose_cb, 10)
    node.create_subscription(OccupancyGrid, args.obstacle_grid_topic, grid_cb, 10)

    optional_topics = {}
    try:
        from game_controller_interface.msg import GameControlData

        def gc_cb(msg):
            state_name = GAME_STATE_MAP.get(int(msg.state), f'STATE_{int(msg.state)}')
            sec = int(msg.secondary_state)
            sub_name = GAME_SUB_STATE_MAP.get(sec, 'FREE_KICK' if sec != 0 else 'NONE')
            frames.update_game_state(state_name, sub_name)

        node.create_subscription(GameControlData, args.game_controller_topic, gc_cb, 10)
        optional_topics['game_controller_topic'] = args.game_controller_topic
    except ImportError:
        optional_topics['game_controller_topic'] = f'{args.game_controller_topic} (未安装消息包)'

    try:
        from booster_msgs.msg import RpcReqMsg

        def loco_cb(msg):
            frames.update_loco_req(msg.header, msg.body)

        node.create_subscription(RpcReqMsg, loco_topic, loco_cb, 20)
        optional_topics['loco_topic'] = loco_topic
    except ImportError:
        optional_topics['loco_topic'] = f'{loco_topic} (未安装消息包)'

    config = {
        'image_topic': args.image_topic,
        'detection_topic': detection_topic,
        'decision_topic': args.decision_topic,
        'pose_topic': pose_topic,
        'obstacle_grid_topic': args.obstacle_grid_topic,
        'max_delta_ms': args.max_delta_ms,
        'obstacle_params': obstacle_params,
        **optional_topics,
    }
    try:
        server = ThreadingHTTPServer((args.host, args.port), handler_for(frames, config))
    except OSError as exc:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if exc.errno == errno.EADDRINUSE:
            print(
                f"端口 {args.host}:{args.port} 已被占用，未启动新实例。"
                "如果已有查看器，请直接打开宿主机 http://127.0.0.1:18081；"
                "无需重复运行启动命令。",
                file=sys.stderr,
            )
            return 1
        raise
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(f'Vision viewer: http://{args.host}:{args.port}', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
