"""Embedded HTTP web controller and live arena map dashboard for collector_node."""

import json
import threading
from collections.abc import Callable
from http import HTTPStatus
from http.server import (
    BaseHTTPRequestHandler,
    ThreadingHTTPServer,
)
from typing import Any
from urllib.parse import (
    parse_qs,
    urlsplit,
)

from fleet_core.constants import CubeReachabilityReason

DEFAULT_WEB_HOST: str = "0.0.0.0"
DEFAULT_WEB_PORT: int = 8081

_RAW_INDEX_HTML: str = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Tri-State-Area Collector Controller</title>
<style>
  body { font-family: system-ui, sans-serif; background: #0f172a; color: #e2e8f0;
         margin: 0; padding: 16px; display: flex; flex-direction: column;
         align-items: center; gap: 14px; }
  .card { background: #1e293b; border-radius: 12px; padding: 16px; width: 100%;
          max-width: 460px; box-shadow: 0 4px 16px rgba(0,0,0,0.35);
          box-sizing: border-box; }
  h1, h2 { margin: 0 0 8px 0; font-size: 1.15rem; display: flex;
           justify-content: space-between; align-items: center; }
  h2 { font-size: 1rem; color: #cbd5e1; }
  .badge { font-size: 0.8rem; padding: 4px 10px; border-radius: 999px;
           background: #334155; font-weight: 700; }
  .badge.auto { background: #16a34a; color: #fff; }
  .grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; margin-top: 12px; }
  button { padding: 16px 8px; border: none; border-radius: 10px; font-size: 1rem;
           font-weight: 700; cursor: pointer; background: #334155; color: #f8fafc;
           touch-action: none; user-select: none; }
  button:active, button.active { background: #2563eb; }
  button.stop { background: #dc2626; }
  button.mode { width: 100%; margin-top: 10px; padding: 12px; background: #0284c7; }
  button.mode.auto { background: #d97706; }
  .kv { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 12px; font-size: 0.9rem; }
  .k { color: #94a3b8; }
  .v { font-family: monospace; text-align: right; }
  .angle-wrap { display: inline-flex; align-items: center; gap: 6px; justify-content: flex-end; }
  .arrow { display: inline-block; font-size: 1.1rem; color: #38bdf8;
           transition: transform 0.1s linear; }
  canvas { width: 100%; height: auto; background: #020617; border-radius: 8px;
           border: 1px solid #334155; display: block; }
  .legend { display: flex; flex-wrap: wrap; gap: 10px; font-size: 0.78rem;
            color: #94a3b8; margin-top: 8px; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%;
         margin-right: 4px; vertical-align: middle; }
  .cubes-list { margin-top: 10px; font-family: monospace; font-size: 0.82rem;
                max-height: 120px; overflow-y: auto; background: #0f172a;
                border-radius: 8px; padding: 8px; border: 1px solid #334155; }
  .cube-row { display: flex; justify-content: space-between; padding: 2px 0; }
  .cube-unreachable { color: #f87171; font-weight: 700; margin-left: 6px; }
</style>
</head>
<body>
<div class="card">
  <h1><span id="robot">collector</span><span id="modeBadge" class="badge">MANUAL</span></h1>
  <div class="kv">
    <div class="k">HAL Mode</div><div class="v" id="halMode">-</div>
    <div class="k">FSM State</div><div class="v" id="fsmState">-</div>
    <div class="k">Line Sensor</div><div class="v" id="lineVal">-</div>
    <div class="k">Heading (&theta;)</div>
    <div class="v angle-wrap">
      <span id="angleArrow" class="arrow">&#10148;</span>
      <span id="angleVal">-</span>
    </div>
    <div class="k">Position (x, y)</div><div class="v" id="poseVal">-</div>
    <div class="k">Pose Source</div><div class="v" id="poseSrc">-</div>
    <div class="k">Pose Lost</div><div class="v" id="poseLostVal">no</div>
    <div class="k">Camera Age</div><div class="v" id="camAge">-</div>
    <div class="k">Target Cube</div><div class="v" id="cubeId">-</div>
  </div>
  <button id="toggleAuto" class="mode">Start AUTO</button>
</div>

<div class="card">
  <h2><span>Arena Map, Path &amp; Cubes</span><span id="cubeCount" class="badge">0 cubes</span></h2>
  <canvas id="arenaCanvas" width="428" height="260"></canvas>
  <div class="legend">
    <span><i class="dot" style="background:#22c55e"></i>Robot</span>
    <span><i class="dot" style="background:#a855f7"></i>Peer</span>
    <span><i class="dot" style="background:#38bdf8"></i>Path</span>
    <span><i class="dot" style="background:#3b82f6"></i>Blue</span>
    <span><i class="dot" style="background:#eab308"></i>Yellow</span>
    <span><i class="dot" style="background:#ef4444"></i>Red</span>
    <span style="color:#f87171;font-weight:700">&#10005; Unreachable</span>
  </div>
  <div id="cubesList" class="cubes-list">No cubes received from camera.</div>
</div>

<div class="card">
  <div style="font-size:0.85rem;color:#94a3b8">
    Hold buttons or keyboard: W/S forward/back, A/D strafe, Q/E rotate, Space stop
  </div>
  <div class="grid">
    <button data-cmd="0,0,1">Q Turn L</button>
    <button data-cmd="1,0,0">W Fwd</button>
    <button data-cmd="0,0,-1">E Turn R</button>
    <button data-cmd="0,1,0">A Strafe L</button>
    <button id="stopBtn" class="stop">STOP</button>
    <button data-cmd="0,-1,0">D Strafe R</button>
    <div></div>
    <button data-cmd="-1,0,0">S Back</button>
    <div></div>
  </div>
</div>

<script>
let activeCmd = null;
let autoEnabled = false;
const canvas = document.getElementById('arenaCanvas');
const ctx = canvas.getContext('2d');
const cubeColors = { blue: '#3b82f6', yellow: '#eab308', red: '#ef4444' };

async function postJson(url, body) {
  try {
    await fetch(url, {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(body),
    });
  } catch (e) {}
}
function sendStop() {
  activeCmd = null;
  postJson('/api/cmd', {vx: 0, vy: 0, wz: 0});
}
document.querySelectorAll('button[data-cmd]').forEach(btn => {
  const [vx, vy, wz] = btn.dataset.cmd.split(',').map(Number);
  const start = (e) => {
    e.preventDefault(); activeCmd = {vx, vy, wz}; btn.classList.add('active');
  };
  const end = (e) => { e.preventDefault(); btn.classList.remove('active'); sendStop(); };
  btn.addEventListener('pointerdown', start);
  btn.addEventListener('pointerup', end);
  btn.addEventListener('pointerleave', end);
  btn.addEventListener('pointercancel', end);
});
document.getElementById('stopBtn').addEventListener('click', () => {
  if (autoEnabled) postJson('/api/mode', {auto: false});
  sendStop();
});
document.getElementById('toggleAuto').addEventListener('click', () => {
  sendStop();
  postJson('/api/mode', {auto: !autoEnabled});
});
const keys = new Set();
const keyMap = { w:[1,0,0], s:[-1,0,0], a:[0,1,0], d:[0,-1,0], q:[0,0,1], e:[0,0,-1] };
window.addEventListener('keydown', (e) => {
  const k = e.key.toLowerCase();
  if (k === ' ') { sendStop(); return; }
  if (keyMap[k]) keys.add(k);
});
window.addEventListener('keyup', (e) => {
  const k = e.key.toLowerCase();
  if (keyMap[k]) { keys.delete(k); if (!keys.size) sendStop(); }
});
setInterval(() => {
  let cmd = activeCmd;
  if (!cmd && keys.size) {
    let vx = 0, vy = 0, wz = 0;
    keys.forEach(k => { vx += keyMap[k][0]; vy += keyMap[k][1]; wz += keyMap[k][2]; });
    cmd = {vx, vy, wz};
  }
  if (cmd && !autoEnabled) postJson('/api/cmd', cmd);
}, 100);

function drawArena(s) {
  const a = s.arena || {width_m:1.165, height_m:0.7, zone_max_x_m:1.28,
                        zone_min_y_m:0.27, zone_max_y_m:0.44, outer_excursion_m:0};
  const outer = a.outer_excursion_m || 0;
  const pad = 22;
  const spanX = a.zone_max_x_m + outer;
  const spanY = a.height_m + outer * 2;
  const scale = Math.min((canvas.width - pad * 2) / spanX,
                         (canvas.height - pad * 2) / spanY);
  const toX = (x) => pad + (x + outer) * scale;
  const toY = (y) => canvas.height - pad - (y + outer) * scale;

  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Allowed outer excursion band (left, bottom, top) when enabled
  if (outer > 0) {
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(
      toX(-outer),
      toY(a.height_m + outer),
      (a.width_m + outer) * scale,
      (a.height_m + outer * 2) * scale
    );
    ctx.restore();
  }

  // Main arena floor and border
  ctx.strokeStyle = '#64748b';
  ctx.lineWidth = 2;
  ctx.strokeRect(toX(0), toY(a.height_m), a.width_m * scale, a.height_m * scale);

  // Blocked right border (above and below delivery notch)
  ctx.strokeStyle = '#ef4444';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(toX(a.width_m), toY(0));
  ctx.lineTo(toX(a.width_m), toY(a.zone_min_y_m));
  ctx.moveTo(toX(a.width_m), toY(a.zone_max_y_m));
  ctx.lineTo(toX(a.width_m), toY(a.height_m));
  ctx.stroke();

  // Pre-zone dashed line (x = 0.85 m)
  ctx.save();
  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = '#475569';
  ctx.beginPath();
  ctx.moveTo(toX(0.85), toY(0));
  ctx.lineTo(toX(0.85), toY(a.height_m));
  ctx.stroke();
  ctx.restore();

  // Delivery notch and green entry line
  ctx.fillStyle = 'rgba(14, 165, 233, 0.2)';
  ctx.fillRect(toX(a.width_m), toY(a.zone_max_y_m),
               (a.zone_max_x_m - a.width_m) * scale,
               (a.zone_max_y_m - a.zone_min_y_m) * scale);
  ctx.strokeStyle = '#22c55e';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(toX(a.width_m), toY(a.zone_min_y_m));
  ctx.lineTo(toX(a.width_m), toY(a.zone_max_y_m));
  ctx.stroke();

  // Planned path polyline
  if (s.path && s.path.length > 1) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(toX(s.path[0][0]), toY(s.path[0][1]));
    for (let i = 1; i < s.path.length; i++) {
      ctx.lineTo(toX(s.path[i][0]), toY(s.path[i][1]));
    }
    ctx.stroke();
  }

  // Target pose marker
  if (s.target_pose && (s.target_pose.x || s.target_pose.y)) {
    const tx = toX(s.target_pose.x), ty = toY(s.target_pose.y);
    ctx.strokeStyle = '#f97316';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(tx - 6, ty); ctx.lineTo(tx + 6, ty);
    ctx.moveTo(tx, ty - 6); ctx.lineTo(tx, ty + 6);
    ctx.stroke();
  }

  // Cubes from overhead camera
  (s.cubes || []).forEach(c => {
    const cx = toX(c.x), cy = toY(c.y);
    const isBlocked = c.reachable === false
      && c.unreachable_reason !== '__WRONG_COLOR__'
      && c.unreachable_reason !== '__RED_OBSTACLE__';
    ctx.save();
    if (isBlocked) ctx.globalAlpha = 0.45;
    ctx.fillStyle = cubeColors[c.color] || '#cbd5e1';
    ctx.fillRect(cx - 5, cy - 5, 10, 10);
    ctx.restore();
    if (isBlocked) {
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx - 6, cy - 6); ctx.lineTo(cx + 6, cy + 6);
      ctx.moveTo(cx - 6, cy + 6); ctx.lineTo(cx + 6, cy - 6);
      ctx.stroke();
    }
    if (c.id === s.target_cube_id) {
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2;
      ctx.strokeRect(cx - 7, cy - 7, 14, 14);
    }
    ctx.fillStyle = isBlocked ? '#fca5a5' : '#e2e8f0';
    ctx.font = '10px monospace';
    ctx.fillText('#' + c.id + (isBlocked ? ' X' : ''), cx + 7, cy + 3);
  });

  // Draw robot helper (scaled chassis + front scoop + capture window)
  function drawBot(p, color, label, fp, isOwn) {
    if (!p) return;
    const rx = toX(p.x), ry = toY(p.y);
    const cosT = Math.cos(p.theta_rad), sinT = Math.sin(p.theta_rad);
    const pt = (lx, ly) => [
      toX(p.x + lx * cosT - ly * sinT),
      toY(p.y + lx * sinT + ly * cosT),
    ];

    if (fp) {
      const rear = fp.chassis_rear_m || 0.093;
      const front = fp.chassis_front_m || 0.093;
      const hw = fp.chassis_half_width_m || 0.0805;
      const baseX = fp.scoop_base_x_m || front;
      const tipX = isOwn ? (fp.scoop_tip_x_m || 0.145) : (fp.peer_scoop_tip_x_m || 0.145);
      const baseHw = fp.scoop_base_half_width_m || 0.075;
      const tipHw = fp.scoop_tip_half_width_m || 0.085;

      // Chassis rectangle
      const cPts = [pt(-rear, -hw), pt(front, -hw), pt(front, hw), pt(-rear, hw)];
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cPts[0][0], cPts[0][1]);
      for (let i = 1; i < cPts.length; i++) ctx.lineTo(cPts[i][0], cPts[i][1]);
      ctx.closePath();
      ctx.stroke();

      // Two separate front paddles (right and left sides, open in the middle)
      const rightBase = pt(baseX, -baseHw);
      const rightTip = pt(tipX, -tipHw);
      const leftBase = pt(baseX, baseHw);
      const leftTip = pt(tipX, tipHw);
      ctx.strokeStyle = isOwn ? '#22d3ee' : '#c084fc';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(rightBase[0], rightBase[1]);
      ctx.lineTo(rightTip[0], rightTip[1]);
      ctx.moveTo(leftBase[0], leftBase[1]);
      ctx.lineTo(leftTip[0], leftTip[1]);
      ctx.stroke();

      // Capture window dashed box for own robot
      if (isOwn && fp.capture_max_ahead_m) {
        const minA = fp.capture_min_ahead_m || 0.02;
        const maxA = fp.capture_max_ahead_m;
        const maxL = fp.capture_max_lateral_m || tipHw;
        const wPts = [pt(minA, -maxL), pt(maxA, -maxL), pt(maxA, maxL), pt(minA, maxL)];
        ctx.save();
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.55)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(wPts[0][0], wPts[0][1]);
        for (let i = 1; i < wPts.length; i++) ctx.lineTo(wPts[i][0], wPts[i][1]);
        ctx.closePath();
        ctx.stroke();
        ctx.restore();
      }

      // Oriented safety ellipse enclosing rear overhang, chassis, and front paddles
      const ellA = isOwn ? fp.ellipse_semi_major_m : fp.peer_ellipse_semi_major_m;
      const ellB = isOwn ? fp.ellipse_semi_minor_m : fp.peer_ellipse_semi_minor_m;
      const ellCx = (isOwn ? fp.ellipse_local_cx_m : fp.peer_ellipse_local_cx_m) || 0;
      if (ellA && ellB) {
        const ec = pt(ellCx, 0);
        ctx.save();
        ctx.strokeStyle = isOwn ? 'rgba(34, 197, 94, 0.55)' : 'rgba(168, 85, 247, 0.55)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.ellipse(ec[0], ec[1], ellA * scale, ellB * scale, -p.theta_rad, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }
    } else {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(rx, ry, 11, 0, Math.PI * 2);
      ctx.stroke();
    }

    const ax = rx + cosT * 16;
    const ay = ry - sinT * 16;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(ax, ay);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(ax, ay, 3, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '10px sans-serif';
    ctx.fillText(label, rx - 14, ry - 18);
  }
  drawBot(s.peer_pose, '#a855f7', 'peer', s.footprint, false);
  const activePose = s.own_pose || s.estimated_pose;
  const botColor = s.pose_source === 'predicted' ? '#f59e0b' : '#22c55e';
  drawBot(activePose, botColor, s.robot_name, s.footprint, true);
}

function renderCubesList(cubes, targetId) {
  const el = document.getElementById('cubesList');
  document.getElementById('cubeCount').textContent = (cubes ? cubes.length : 0) + ' cubes';
  if (!cubes || !cubes.length) {
    el.textContent = 'No cubes received from camera.';
    return;
  }
  el.innerHTML = cubes.map(c => {
    const col = cubeColors[c.color] || '#cbd5e1';
    const star = c.id === targetId ? ' *' : '';
    let tag = '';
    if (c.unreachable_reason === '__WRONG_COLOR__') {
      tag = '<span style="color:#64748b;margin-left:6px">other robot</span>';
    } else if (c.unreachable_reason === '__RED_OBSTACLE__') {
      tag = '<span style="color:#94a3b8;margin-left:6px">obstacle</span>';
    } else if (c.unreachable_reason === '__IN_ZONE__') {
      tag = '<span style="color:#4ade80;margin-left:6px">delivered</span>';
    } else if (c.reachable === false) {
      const rsn = c.unreachable_reason && c.unreachable_reason !== '__UNREACHABLE__'
        ? ' (' + c.unreachable_reason + ')' : '';
      tag = '<span class="cube-unreachable">UNREACHABLE' + rsn + '</span>';
    }
    return '<div class="cube-row">'
      + '<span><i class="dot" style="background:' + col + '"></i>#' + c.id
      + ' ' + c.color + star + tag + '</span>'
      + '<span>(' + c.x.toFixed(2) + ' m, ' + c.y.toFixed(2) + ' m)</span></div>';
  }).join('');
}

setInterval(async () => {
  try {
    const r = await fetch('/api/status');
    const s = await r.json();
    autoEnabled = !!s.auto_enabled;
    document.getElementById('robot').textContent = s.robot_name.toUpperCase();
    const badge = document.getElementById('modeBadge');
    badge.textContent = autoEnabled ? 'AUTO' : 'MANUAL';
    badge.className = 'badge ' + (autoEnabled ? 'auto' : '');
    const btn = document.getElementById('toggleAuto');
    btn.textContent = autoEnabled ? 'Pause AUTO (Switch to MANUAL)' : 'Start AUTO';
    btn.className = 'mode ' + (autoEnabled ? 'auto' : '');
    document.getElementById('halMode').textContent = s.hal_mode;
    document.getElementById('fsmState').textContent = s.fsm_state;
    document.getElementById('lineVal').textContent = s.line_detected ? 'BLACK' : 'white';
    document.getElementById('angleVal').textContent = s.angle_text || '-';
    const arrow = document.getElementById('angleArrow');
    if (s.own_pose) {
      arrow.style.transform = 'rotate(' + (-s.own_pose.theta_deg) + 'deg)';
      arrow.style.opacity = '1';
    } else {
      arrow.style.opacity = '0.3';
    }
    document.getElementById('poseVal').textContent = s.pose_text;
    const srcEl = document.getElementById('poseSrc');
    srcEl.textContent = s.pose_source === 'predicted'
      ? ('predicted (' + (s.blind_s || 0).toFixed(2) + 's)')
      : (s.pose_source || '-');
    srcEl.style.color = s.pose_source === 'predicted' ? '#f59e0b' : '#e2e8f0';
    const lostEl = document.getElementById('poseLostVal');
    lostEl.textContent = s.pose_lost ? ('YES (' + s.pose_lost_s.toFixed(1) + ' s)') : 'no';
    lostEl.style.color = s.pose_lost ? '#f87171' : '#e2e8f0';
    document.getElementById('camAge').textContent = s.camera_age_text;
    document.getElementById('cubeId').textContent = String(s.target_cube_id);
    drawArena(s);
    renderCubesList(s.cubes, s.target_cube_id);
  } catch (e) {}
}, 250);
</script>
</body>
</html>
"""

INDEX_HTML: str = (
    _RAW_INDEX_HTML.replace(
        "__WRONG_COLOR__",
        CubeReachabilityReason.WRONG_COLOR.value,
    )
    .replace(
        "__RED_OBSTACLE__",
        CubeReachabilityReason.RED_OBSTACLE.value,
    )
    .replace(
        "__IN_ZONE__",
        CubeReachabilityReason.IN_ZONE.value,
    )
    .replace(
        "__UNREACHABLE__",
        CubeReachabilityReason.UNREACHABLE.value,
    )
)


class CollectorWebServer:
    """Runs a background HTTP server for manual teleop and live arena monitoring."""

    def __init__(
        self,
        *,
        host: str = DEFAULT_WEB_HOST,
        port: int = DEFAULT_WEB_PORT,
        get_status: Callable[[], dict[str, Any]],
        on_cmd: Callable[[float, float, float], None],
        on_mode: Callable[[bool], None],
        get_logs: Callable[[int], list[dict[str, Any]]] | None = None,
    ) -> None:
        """Binds the HTTP server and starts a daemon thread to serve requests."""
        self._get_status = get_status
        self._on_cmd = on_cmd
        self._on_mode = on_mode
        self._get_logs = get_logs
        handler_cls = self._build_handler()
        self._server = ThreadingHTTPServer(
            (host, port),
            handler_cls,
        )
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            daemon=True,
        )
        self._thread.start()

    def close(self) -> None:
        """Stops the HTTP server cleanly."""
        self._server.shutdown()
        self._server.server_close()

    def _build_handler(self) -> type[BaseHTTPRequestHandler]:
        """Creates a request handler bound to this server's callbacks."""
        server_ref = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                server_ref._dispatch_get(self)

            def do_POST(self) -> None:  # noqa: N802
                server_ref._dispatch_post(self)

        return _Handler

    def _dispatch_get(self, handler: BaseHTTPRequestHandler) -> None:
        """Serves HTML, status JSON, or log entries for a GET request."""
        parsed = urlsplit(handler.path)
        if parsed.path == "/":
            _send_http_bytes(handler, INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
            return

        if parsed.path == "/api/status":
            _send_http_bytes(
                handler, json.dumps(self._get_status()).encode("utf-8"), "application/json"
            )
            return

        if parsed.path == "/api/log":
            since_seq = _parse_since_seq(parsed.query)
            entries = self._get_logs(since_seq) if self._get_logs is not None else []
            _send_http_bytes(handler, json.dumps(entries).encode("utf-8"), "application/json")
            return

        handler.send_error(HTTPStatus.NOT_FOUND)

    def _dispatch_post(self, handler: BaseHTTPRequestHandler) -> None:
        """Handles manual velocity or auto-mode POST commands."""
        length = int(handler.headers.get("Content-Length", "0"))
        raw = handler.rfile.read(length) if length > 0 else b"{}"
        try:
            data = json.loads(raw.decode("utf-8"))
        except ValueError:
            handler.send_error(HTTPStatus.BAD_REQUEST)
            return

        if handler.path == "/api/cmd":
            self._on_cmd(
                float(data.get("vx", 0.0)),
                float(data.get("vy", 0.0)),
                float(data.get("wz", 0.0)),
            )
            _send_http_bytes(handler, b'{"ok":true}', "application/json")
            return

        if handler.path == "/api/mode":
            self._on_mode(bool(data.get("auto", False)))
            _send_http_bytes(handler, b'{"ok":true}', "application/json")
            return

        handler.send_error(HTTPStatus.NOT_FOUND)


def _send_http_bytes(
    handler: BaseHTTPRequestHandler,
    payload: bytes,
    content_type: str,
) -> None:
    """Writes an HTTP 200 response with the given payload and content type."""
    handler.send_response(HTTPStatus.OK)
    handler.send_header("Content-Type", content_type)
    handler.send_header("Content-Length", str(len(payload)))
    handler.end_headers()
    handler.wfile.write(payload)


def _parse_since_seq(query: str) -> int:
    """Parses the integer `since` query parameter, defaulting to 0."""
    values = parse_qs(query).get("since")
    if not values:
        return 0

    try:
        return max(0, int(values[0]))
    except ValueError:
        return 0
