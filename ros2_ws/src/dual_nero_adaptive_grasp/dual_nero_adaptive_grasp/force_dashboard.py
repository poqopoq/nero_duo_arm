#!/usr/bin/env python3
"""Browser dashboard for live left/right fingertip force readings."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


PAGE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>双指力监控</title>
<style>
:root {
  color-scheme: dark;
  --bg: #08111d;
  --panel: #101d2e;
  --panel2: #14243a;
  --line: #263b56;
  --text: #eef6ff;
  --muted: #8fa5bd;
  --a: #32d6ff;
  --b: #ffb44a;
  --target: #ffffff;
  --ok: #53e68a;
  --bad: #ff6577;
}
* { box-sizing: border-box; }
body {
  margin: 0;
  min-height: 100vh;
  background: radial-gradient(circle at top, #132946 0, var(--bg) 50%);
  color: var(--text);
  font-family: Inter, "Noto Sans SC", system-ui, sans-serif;
}
main { width: min(1180px, 94vw); margin: 28px auto 46px; }
header { display: flex; justify-content: space-between; align-items: end; gap: 16px; margin-bottom: 22px; }
h1 { margin: 0; font-size: clamp(24px, 3vw, 38px); letter-spacing: .02em; }
#subtitle { color: var(--muted); margin-top: 7px; font-size: 14px; }
#state { font-weight: 800; letter-spacing: .08em; color: var(--ok); }
.grid { display: grid; grid-template-columns: 1fr 1fr; gap: 18px; }
.card {
  background: linear-gradient(160deg, var(--panel2), var(--panel));
  border: 1px solid var(--line);
  border-radius: 20px;
  padding: 20px;
  box-shadow: 0 18px 50px #0004;
}
.finger-head { display: flex; justify-content: space-between; align-items: baseline; }
.finger-name { font-size: 18px; font-weight: 800; }
.finger-role { color: var(--muted); font-size: 13px; }
.value { margin-top: 16px; font-size: clamp(48px, 7vw, 84px); line-height: .95; font-variant-numeric: tabular-nums; font-weight: 800; }
.unit { font-size: 20px; color: var(--muted); margin-left: 8px; font-weight: 600; }
.track { height: 16px; margin-top: 22px; background: #07111d; border-radius: 99px; overflow: hidden; border: 1px solid #20334d; }
.fill { height: 100%; width: 0%; border-radius: 99px; transition: width .14s linear; }
.a .fill, .a .value { color: var(--a); }
.b .fill, .b .value { color: var(--b); }
.a .fill { background: linear-gradient(90deg, #127e9e, var(--a)); }
.b .fill { background: linear-gradient(90deg, #a76313, var(--b)); }
.metrics { display: grid; grid-template-columns: repeat(4, 1fr); gap: 12px; margin-top: 18px; }
.metric { background: #0c1828; border: 1px solid var(--line); border-radius: 14px; padding: 13px 15px; }
.metric label { display: block; color: var(--muted); font-size: 12px; margin-bottom: 7px; }
.metric strong { font-size: 20px; font-variant-numeric: tabular-nums; }
.chart-card { margin-top: 18px; }
.chart-head { display: flex; justify-content: space-between; align-items: center; gap: 14px; margin-bottom: 14px; }
.chart-head h2 { margin: 0; font-size: 16px; }
select {
  color: var(--text); background: #0b1726; border: 1px solid var(--line);
  border-radius: 10px; padding: 7px 10px; font: inherit;
}
canvas { display: block; width: 100%; height: 300px; }
.legend { display: flex; gap: 18px; color: var(--muted); font-size: 13px; margin-top: 10px; }
.legend i { display: inline-block; width: 18px; height: 3px; vertical-align: middle; margin-right: 6px; border-radius: 2px; }
footer { display: flex; justify-content: space-between; color: var(--muted); font-size: 13px; margin-top: 18px; }
#online.ok { color: var(--ok); }
#online.bad { color: var(--bad); }
@media (max-width: 760px) {
  .grid { grid-template-columns: 1fr; }
  .metrics { grid-template-columns: 1fr 1fr; }
  header { align-items: start; flex-direction: column; }
}
</style>
</head>
<body>
<main>
  <header>
    <div>
      <h1>双指力实时监控</h1>
      <div id="subtitle">右夹爪 · 右指 A / 左指 B</div>
    </div>
    <div>状态：<span id="state">--</span></div>
  </header>

  <section class="grid">
    <article class="card a">
      <div class="finger-head"><span class="finger-name" id="aName">右指 A</span><span class="finger-role">Face A</span></div>
      <div class="value"><span id="aValue">--</span><span class="unit">力单位</span></div>
      <div class="track"><div class="fill" id="aBar"></div></div>
    </article>
    <article class="card b">
      <div class="finger-head"><span class="finger-name" id="bName">左指 B</span><span class="finger-role">Face B</span></div>
      <div class="value"><span id="bValue">--</span><span class="unit">力单位</span></div>
      <div class="track"><div class="fill" id="bBar"></div></div>
    </article>
  </section>

  <section class="metrics">
    <div class="metric"><label>总法向力</label><strong id="normal">--</strong></div>
    <div class="metric"><label>目标力</label><strong id="target">--</strong></div>
    <div class="metric"><label>左右差值</label><strong id="delta">--</strong></div>
    <div class="metric"><label>切向力</label><strong id="tangent">--</strong></div>
  </section>

  <section class="card chart-card">
    <div class="chart-head">
      <h2>最近 30 秒</h2>
      <label>显示量程 <select id="scale"><option>1</option><option>2</option><option selected>5</option><option>10</option><option>20</option></select></label>
    </div>
    <canvas id="chart" role="img" aria-label="左指和右指法向力最近三十秒时间曲线"></canvas>
    <div class="legend"><span><i style="background:#32d6ff"></i><span id="aLegend">右指 A</span></span><span><i style="background:#ffb44a"></i><span id="bLegend">左指 B</span></span><span><i style="background:#fff"></i>目标力</span></div>
  </section>

  <footer><span id="online">等待数据</span><span id="updated">--</span></footer>
</main>
<script>
const HISTORY_MS = 30000;
const POLL_MS = 100;
const history = [];
const $ = id => document.getElementById(id);
const canvas = $('chart');
const ctx = canvas.getContext('2d');

function num(v) {
  return typeof v === 'number' && Number.isFinite(v) ? v : null;
}
function fmt(v, digits = 3) {
  const x = num(v);
  return x === null ? '--' : x.toFixed(digits);
}
function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  canvas.width = Math.max(1, Math.round(rect.width * dpr));
  canvas.height = Math.max(1, Math.round(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}
function draw() {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  ctx.clearRect(0, 0, w, h);
  const pad = {l: 48, r: 14, t: 12, b: 26};
  const iw = Math.max(1, w - pad.l - pad.r);
  const ih = Math.max(1, h - pad.t - pad.b);
  const maxY = Math.max(0.1, Number($('scale').value));
  ctx.strokeStyle = '#263b56';
  ctx.fillStyle = '#8fa5bd';
  ctx.lineWidth = 1;
  ctx.font = '12px system-ui';
  for (let i = 0; i <= 5; i++) {
    const y = pad.t + ih * i / 5;
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
    const label = (maxY * (1 - i / 5)).toFixed(1);
    ctx.fillText(label, 4, y + 4);
  }
  if (history.length < 2) return;
  const now = history[history.length - 1].t;
  const xFor = t => pad.l + iw * (1 - (now - t) / HISTORY_MS);
  const yFor = v => pad.t + ih * (1 - clamp(v / maxY, 0, 1));
  const line = (key, color) => {
    ctx.beginPath();
    let started = false;
    for (const p of history) {
      const v = num(p[key]);
      if (v === null) continue;
      const x = xFor(p.t), y = yFor(v);
      if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
    }
    if (started) { ctx.strokeStyle = color; ctx.lineWidth = 2.2; ctx.stroke(); }
  };
  line('a', '#32d6ff');
  line('b', '#ffb44a');
  line('target', '#ffffff');
}
async function poll() {
  try {
    const r = await fetch('/api/forces', {cache: 'no-store'});
    const d = await r.json();
    const a = num(d.a), b = num(d.b), target = num(d.target_force);
    $('aValue').textContent = fmt(a);
    $('bValue').textContent = fmt(b);
    $('normal').textContent = fmt(d.normal_force);
    $('target').textContent = fmt(target);
    $('delta').textContent = fmt(a !== null && b !== null ? Math.abs(a - b) : null);
    $('tangent').textContent = fmt(d.tangential_force);
    const scale = Math.max(0.1, Number($('scale').value));
    $('aBar').style.width = `${clamp((a || 0) / scale, 0, 1) * 100}%`;
    $('bBar').style.width = `${clamp((b || 0) / scale, 0, 1) * 100}%`;
    $('state').textContent = d.state || '--';
    $('aName').textContent = d.face_a_label || '右指 A';
    $('bName').textContent = d.face_b_label || '左指 B';
    $('aLegend').textContent = d.face_a_label || '右指 A';
    $('bLegend').textContent = d.face_b_label || '左指 B';
    $('subtitle').textContent = `${d.side === 'right' ? '右' : '左'}夹爪 · ${d.face_a_label || '右指 A'} / ${d.face_b_label || '左指 B'}`;
    const online = Boolean(d.online);
    $('online').textContent = online ? '数据在线' : '数据超时';
    $('online').className = online ? 'ok' : 'bad';
    $('updated').textContent = `更新 ${new Date().toLocaleTimeString()}`;
    history.push({t: performance.now(), a, b, target});
    const cutoff = performance.now() - HISTORY_MS;
    while (history.length && history[0].t < cutoff) history.shift();
    draw();
  } catch (_) {
    $('online').textContent = '仪表盘连接失败';
    $('online').className = 'bad';
  }
}
$('scale').addEventListener('change', draw);
window.addEventListener('resize', resizeCanvas);
resizeCanvas();
poll();
setInterval(poll, POLL_MS);
</script>
</body>
</html>
'''


class ForceStore:

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._values = {
            'a': None,
            'b': None,
            'normal_force': None,
            'target_force': None,
            'tangential_force': None,
            'state': 'UNKNOWN',
            'side': 'right',
            'face_a_label': '右指 A',
            'face_b_label': '左指 B',
        }
        self._last_update = 0.0

    def set_float(self, key: str, value: float) -> None:
        with self._lock:
            self._values[key] = float(value)
            self._last_update = time.monotonic()

    def set_state(self, value: str) -> None:
        with self._lock:
            self._values['state'] = value or 'UNKNOWN'
            self._last_update = time.monotonic()

    def set_side(self, side: str) -> None:
        with self._lock:
            self._values['side'] = side

    def set_labels(self, face_a_label: str, face_b_label: str) -> None:
        with self._lock:
            self._values['face_a_label'] = face_a_label
            self._values['face_b_label'] = face_b_label

    def snapshot(self, stale_timeout: float) -> dict:
        with self._lock:
            values = dict(self._values)
            age = time.monotonic() - self._last_update if self._last_update else 1e9
        values['age_sec'] = age
        values['online'] = age <= stale_timeout and all(
            values.get(key) is not None
            for key in ('a', 'b', 'normal_force', 'target_force')
        )
        return values


class DashboardHandler(BaseHTTPRequestHandler):

    store: ForceStore | None = None
    stale_timeout = 1.0

    def log_message(self, format_string: str, *args) -> None:
        return

    def _send(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path in {'/', '/index.html'}:
            self._send(200, 'text/html; charset=utf-8', PAGE.encode('utf-8'))
            return
        if self.path == '/api/forces':
            payload = self.store.snapshot(self.stale_timeout)
            self._send(
                200, 'application/json; charset=utf-8',
                json.dumps(payload).encode('utf-8'))
            return
        if self.path == '/health':
            self._send(200, 'application/json', b'{"ok":true}')
            return
        self._send(404, 'text/plain; charset=utf-8', b'not found')


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


class ForceDashboard(Node):

    def __init__(self) -> None:
        super().__init__('force_dashboard')
        self.declare_parameter('side', 'right')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8090)
        self.declare_parameter('stale_timeout_sec', 1.0)
        self.declare_parameter('face_a_label', '右指 A')
        self.declare_parameter('face_b_label', '左指 B')
        self._side = str(self.get_parameter('side').value).strip().lower()
        self._host = str(self.get_parameter('host').value)
        self._port = int(self.get_parameter('port').value)
        self._stale_timeout = float(
            self.get_parameter('stale_timeout_sec').value)
        self._face_a_label = str(self.get_parameter('face_a_label').value)
        self._face_b_label = str(self.get_parameter('face_b_label').value)
        if self._side not in {'left', 'right'}:
            raise ValueError("side must be 'left' or 'right'")

        self._store = ForceStore()
        self._store.set_side(self._side)
        self._store.set_labels(self._face_a_label, self._face_b_label)
        prefix = f'/{self._side}_adaptive_grasp'
        self.create_subscription(
            Float32, f'{prefix}/normal_force_a',
            lambda msg: self._store.set_float('a', msg.data), 10)
        self.create_subscription(
            Float32, f'{prefix}/normal_force_b',
            lambda msg: self._store.set_float('b', msg.data), 10)
        self.create_subscription(
            Float32, f'{prefix}/normal_force',
            lambda msg: self._store.set_float('normal_force', msg.data), 10)
        self.create_subscription(
            Float32, f'{prefix}/target_force',
            lambda msg: self._store.set_float('target_force', msg.data), 10)
        self.create_subscription(
            Float32, f'{prefix}/tangential_force',
            lambda msg: self._store.set_float('tangential_force', msg.data), 10)
        self.create_subscription(
            String, f'{prefix}/state',
            lambda msg: self._store.set_state(msg.data), 10)

        DashboardHandler.store = self._store
        DashboardHandler.stale_timeout = self._stale_timeout
        self._server = ReusableThreadingHTTPServer(
            (self._host, self._port), DashboardHandler)
        self._server_thread = threading.Thread(
            target=self._server.serve_forever,
            name='force-dashboard-http', daemon=True)
        self._server_thread.start()
        self.get_logger().info(
            f'force dashboard: http://{self._host}:{self._port}/ '
            f'(side={self._side})')

    def destroy_node(self) -> bool:
        self._server.shutdown()
        self._server.server_close()
        if self._server_thread.is_alive():
            self._server_thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ForceDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
