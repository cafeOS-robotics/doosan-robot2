#!/usr/bin/env python3
"""Local cell UI: two cameras + gripper open/close buttons with response timing.

  python3 tools/cell_ui.py [--top 4] [--wrist 14] [--port 8080]
  then open http://127.0.0.1:8080

Bound to 127.0.0.1 only. Images are streamed, never stored.

For every gripper command the timeline is recorded (monotonic clock, ms after the
moment the goal is sent):
  accepted  - the driver accepted the goal
  fb_move   - first action feedback whose finger gap moved > 0.5 mm from the start
  cam_move  - first wrist-camera frame that differs from the frame at send time by more than
              the still-view noise floor + 1 grey level (mean absdiff, 160x120 grey)
              (includes the camera's own exposure + USB delay, roughly 30-70 ms)
  done      - result received (outcome, final gap, current)
The gripper driver polls the flange at about 4 Hz with ~0.24 s per full read, and a
command can wait for a poll read already in progress; this UI makes that visible.
"""
import argparse
import json
import threading
from collections import deque
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from control_msgs.action import GripperCommand

NS = '/dsr01'


class Camera:
    def __init__(self, index, rotate180=False, name=''):
        self.index, self.rotate, self.name = index, rotate180, name
        self.lock = threading.Lock()
        self.jpeg = None
        self.gray = None
        self.t = 0.0
        self.listeners = []          # callbacks(frame_gray, t)
        self.ok = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while cap.isOpened():
                ok, f = cap.read()
                t = time.monotonic()
                if not ok:
                    break
                if self.rotate:
                    f = cv2.rotate(f, cv2.ROTATE_180)
                g = cv2.cvtColor(cv2.resize(f, (160, 120)), cv2.COLOR_BGR2GRAY)
                ok2, j = cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 70])
                with self.lock:
                    self.jpeg, self.gray, self.t, self.ok = j.tobytes(), g, t, True
                for cb in list(self.listeners):
                    cb(g, t)
            self.ok = False
            cap.release()
            time.sleep(1.0)

    def latest(self):
        with self.lock:
            return self.jpeg, self.gray, self.t


class Gripper:
    def __init__(self, node, wrist):
        self.node = node
        self.client = ActionClient(node, GripperCommand, f'{NS}/gripper/gripper_cmd')
        self.wrist = wrist
        self.lock = threading.Lock()
        self.events = []             # newest last
        self.busy = False
        wrist.listeners.append(self._on_frame)
        self._watch = None           # (record, reference gray, threshold)
        self._recent = deque(maxlen=15)   # recent wrist frames while idle, for the noise floor

    def _on_frame(self, g, t):
        w = self._watch
        if w is None:
            self._recent.append(g)
            return
        rec, ref, thr = w
        if t <= rec['_t0']:
            return
        diff = float(np.mean(cv2.absdiff(g, ref)))
        if diff > thr:
            rec['cam_move'] = round((t - rec['_t0']) * 1000, 1)
            rec['cam_diff'] = round(diff, 1)
            self._watch = None
        elif t - rec['_t0'] > 5.0:
            self._watch = None

    def command(self, kind, width_m, effort):
        with self.lock:
            if self.busy:
                return {'error': 'previous command still running'}
            self.busy = True
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.busy = False
            return {'error': 'gripper action server not available'}
        _, ref, _ = self.wrist.latest()
        rec = {'id': len(self.events) + 1, 'kind': kind, 'width_mm': round(width_m * 1000, 1),
               'effort_ma': effort, 'wall': time.strftime('%H:%M:%S')}
        if ref is not None:
            # threshold = noise floor of the still view (largest change between the latest
            # frame and the frames before it) + 1 grey level: catches the first visible motion
            recent = list(self._recent)[:-1]
            noise = max((float(np.mean(cv2.absdiff(f, ref))) for f in recent), default=5.0)
            thr = noise + 1.0
            self._watch = (rec, ref.copy(), thr)
        goal = GripperCommand.Goal()
        goal.command.position = float(width_m)
        goal.command.max_effort = float(effort)
        state = {'start': None}

        def on_fb(msg):
            fb = msg.feedback
            if state['start'] is None:
                state['start'] = fb.position
            elif 'fb_move' not in rec and abs(fb.position - state['start']) > 0.0005:
                rec['fb_move'] = round((time.monotonic() - rec['_t0']) * 1000, 1)

        def on_result(fut):
            r = fut.result().result
            rec['done'] = round((time.monotonic() - rec['_t0']) * 1000, 1)
            rec['final_mm'] = round(r.position * 1000, 1)
            rec['current_ma'] = round(r.effort)
            rec['outcome'] = 'reached' if r.reached_goal else ('stalled' if r.stalled else 'other')
            self.busy = False

        def on_goal(fut):
            gh = fut.result()
            rec['accepted'] = round((time.monotonic() - rec['_t0']) * 1000, 1)
            if not gh.accepted:
                rec['outcome'] = 'rejected'
                self.busy = False
                return
            gh.get_result_async().add_done_callback(on_result)

        with self.lock:
            self.events.append(rec)
            self.events = self.events[-50:]
        rec['_t0'] = time.monotonic()
        self.client.send_goal_async(goal, feedback_callback=on_fb).add_done_callback(on_goal)
        return {'ok': True, 'id': rec['id']}

    def history(self):
        with self.lock:
            return [{k: v for k, v in e.items() if not k.startswith('_')} for e in self.events]


PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<title>cafeOS cell</title>
<style>
:root{--bg:#ffffff;--ink:#191919;--ink2:#666;--line:#e6e6e6;--acc:#257de0}
@media (prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--line:#333;--acc:#338ced}}
body{margin:0;font:14px system-ui,sans-serif;background:var(--bg);color:var(--ink)}
header{padding:10px 16px;border-bottom:1px solid var(--line);display:flex;gap:16px;align-items:center}
h1{font-size:16px;margin:0}
.cams{display:grid;grid-template-columns:1fr 1fr;gap:8px;padding:8px 16px}
.cam{border:1px solid var(--line);border-radius:6px;overflow:hidden}
.cam div{padding:4px 8px;color:var(--ink2);font-size:12px}
.cam img{width:100%;display:block;background:#000;aspect-ratio:4/3}
.ctl{padding:8px 16px;display:flex;gap:12px;align-items:center;flex-wrap:wrap}
button{font:inherit;padding:10px 22px;border-radius:6px;border:1px solid var(--acc);background:var(--acc);color:#fff;cursor:pointer}
button.sec{background:transparent;color:var(--acc)}
button:disabled{opacity:.4;cursor:default}
label{color:var(--ink2)} input{width:70px;font:inherit;padding:4px;background:transparent;color:var(--ink);border:1px solid var(--line);border-radius:4px}
table{border-collapse:collapse;margin:8px 16px 24px;font-variant-numeric:tabular-nums}
th,td{padding:4px 10px;border-bottom:1px solid var(--line);text-align:right}
th{color:var(--ink2);font-weight:500} td:first-child,th:first-child{text-align:left}
#msg{color:var(--ink2)}
</style></head><body>
<header><h1>cafeOS 셀 모니터</h1><span id="msg"></span></header>
<section class="cams">
 <div class="cam"><div>탑뷰 고정 카메라</div><img src="/cam/top" alt="top camera"></div>
 <div class="cam"><div>손목 카메라 (D455F, 180° 회전)</div><img src="/cam/wrist" alt="wrist camera"></div>
</section>
<section class="ctl">
 <button id="close">그리퍼 닫기</button>
 <button id="open" class="sec">그리퍼 열기</button>
 <label>닫기 폭 <input id="cw" type="number" value="0" step="1"> mm</label>
 <label>열기 폭 <input id="ow" type="number" value="100" step="1"> mm</label>
 <label>전류 <input id="ef" type="number" value="150" step="5"> mA</label>
</section>
<table><thead><tr><th>#</th><th>시각</th><th>명령</th><th>목표 mm</th><th>수락 ms</th><th>움직임 보고 ms</th>
<th>카메라 움직임 ms</th><th>완료 ms</th><th>최종 mm</th><th>전류 mA</th><th>결과</th></tr></thead><tbody id="log"></tbody></table>
<script>
const $=id=>document.getElementById(id);
async function send(kind){
  const w = kind==='close' ? +$('cw').value : +$('ow').value;
  const r = await fetch('/api/gripper',{method:'POST',headers:{'Content-Type':'application/json'},
     body:JSON.stringify({kind, width_mm:w, effort_ma:+$('ef').value})});
  const j = await r.json(); $('msg').textContent = j.error || '';
}
$('close').onclick=()=>send('close'); $('open').onclick=()=>send('open');
const f=v=>v===undefined?'–':v;
async function poll(){
  try{const j=await (await fetch('/api/events')).json();
    $('log').innerHTML=j.events.slice().reverse().map(e=>`<tr><td>${e.id}</td><td>${e.wall}</td><td>${e.kind==='close'?'닫기':'열기'}</td>
      <td>${e.width_mm}</td><td>${f(e.accepted)}</td><td>${f(e.fb_move)}</td><td>${f(e.cam_move)}</td><td>${f(e.done)}</td>
      <td>${f(e.final_mm)}</td><td>${f(e.current_ma)}</td><td>${f(e.outcome)}</td></tr>`).join('');
    $('close').disabled=$('open').disabled=j.busy;}catch(e){}
  setTimeout(poll,300);
}
poll();
</script></body></html>"""


def make_handler(cams, gripper):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            b = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == '/':
                b = PAGE.encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(b)))
                self.end_headers()
                self.wfile.write(b)
            elif self.path in ('/cam/top', '/cam/wrist'):
                cam = cams[self.path.split('/')[-1]]
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                last = 0.0
                try:
                    while True:
                        j, _, t = cam.latest()
                        if j is None or t == last:
                            time.sleep(0.01)
                            continue
                        last = t
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path == '/api/events':
                self._json({'events': gripper.history(), 'busy': gripper.busy})
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != '/api/gripper':
                return self.send_error(404)
            n = int(self.headers.get('Content-Length', 0))
            try:
                req = json.loads(self.rfile.read(n) or b'{}')
                kind = req.get('kind')
                width = float(req.get('width_mm', 0)) / 1000.0
                effort = float(req.get('effort_ma', 150))
            except (ValueError, TypeError):
                return self._json({'error': 'bad request'}, 400)
            if kind not in ('open', 'close') or not (0.0 <= width <= 0.110) or not (1 <= effort <= 661):
                return self._json({'error': 'width 0-110 mm, current 1-661 mA'}, 400)
            self._json(gripper.command(kind, width, effort))
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--top', type=int, default=4, help='/dev/videoN of the fixed top camera')
    ap.add_argument('--wrist', type=int, default=14, help='/dev/videoN of the D455F color stream')
    ap.add_argument('--port', type=int, default=8080)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('cell_ui')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    cams = {'top': Camera(a.top, False, 'top'), 'wrist': Camera(a.wrist, True, 'wrist')}
    gripper = Gripper(node, cams['wrist'])
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), make_handler(cams, gripper))
    srv.daemon_threads = True
    print(f'cell UI on http://127.0.0.1:{a.port}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        ex.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
