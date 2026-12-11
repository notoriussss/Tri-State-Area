"""Embedded HTTP web controller and live arena map dashboard for collector_node."""

import json
import math
import threading
from collections.abc import Callable
from http import HTTPStatus
from http.server import (
    BaseHTTPRequestHandler,
    ThreadingHTTPServer,
)
from typing import Any

from fleet_core.constants import MAX_CONTROL_BODY_BYTES
from fleet_core.stop_gate import ControlStatus, StopGate

DEFAULT_WEB_HOST: str = "0.0.0.0"
DEFAULT_WEB_PORT: int = 8081

INDEX_HTML: str = """<!DOCTYPE html>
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
  <button id="resumeManual">Enable MANUAL</button>
  <p id="stopFeedback" role="status">Stop latch active. Enable a mode explicitly.</p>
  <p id="safetyStopVal" role="status"></p>
    <button data-cmd="0,-1,0">D Strafe R</button>
    <div></div>
    <button data-cmd="-1,0,0">S Back</button>
    <div></div>
  </div>
</div>

<script>
let activeCmd = null;
let autoEnabled = false;
let controlToken = null;
let stopLatched = true;
let stopPending = false;
let modePending = false;
let modePostPending = false;
let modeAwaitingConfirmation = false;
let localStop = true;
let uiGeneration = 0;
let statusPollSequence = 0;
let lastAppliedStatusSequence = 0;
const keys = new Set();
const keyMap = { w:[1,0,0], s:[-1,0,0], a:[0,1,0], d:[0,-1,0], q:[0,0,1], e:[0,0,-1] };
const canvas = document.getElementById('arenaCanvas');
const ctx = canvas.getContext('2d');
const cubeColors = { blue: '#3b82f6', yellow: '#eab308', red: '#ef4444' };
const feedback = document.getElementById('stopFeedback');

function clearInput() {
  activeCmd = null;
  keys.clear();
  document.querySelectorAll('button[data-cmd]').forEach(b => b.classList.remove('active'));
}
async function postJson(url, body) {
  const response = await fetch(url, {
    method: 'POST',
    headers: {'Content-Type':'application/json'},
    body: JSON.stringify({...body, control_token:controlToken}),
    signal: AbortSignal.timeout(1500),
  });
  if (!response.ok) throw Error('HTTP ' + response.status);
  return await response.json();
}
async function sendStop() {
  const generation = ++uiGeneration;
  clearInput();
  localStop = true;
  stopLatched = true;
  stopPending = true;
  modePending = false;
  modeAwaitingConfirmation = false;
  feedback.textContent = 'STOP requested; awaiting controller acknowledgement';
  try {
    const data = await postJson('/api/stop', {});
    if (generation !== uiGeneration) return;
    controlToken = data.control_token;
    autoEnabled = false;
    feedback.textContent = 'STOP acknowledged by software. Physical stop not measured.';
  } catch (e) {
    if (generation !== uiGeneration) return;
    feedback.textContent = 'STOP NOT CONFIRMED - use physical power cut. ' + e.message;
  } finally {
    if (generation === uiGeneration) {
      stopPending = false;
      stopLatched = true;
      localStop = true;
    }
  }
}
async function enableMode(auto) {
  clearInput();
  if (stopPending || modePending || modePostPending) return;
  const generation = ++uiGeneration;
  localStop = true;
  autoEnabled = false;
  modePostPending = true;
  modeAwaitingConfirmation = true;
  try {
    const data = await postJson('/api/mode', {auto});
    if (generation !== uiGeneration) return;
    controlToken = data.control_token;
    stopLatched = !!data.stop_latched;
    modePending = !!data.mode_pending;
    localStop = stopLatched || modePending;
    autoEnabled = !localStop && auto;
    feedback.textContent = modePending
      ? 'Mode pending; awaiting controller validation. Motion remains inhibited.'
      : (stopLatched ? 'Mode not enabled' : 'Mode enabled explicitly');
    modeAwaitingConfirmation = modePending;
  } catch (e) {
    if (generation !== uiGeneration) return;
    stopLatched = true;
    localStop = true;
    modePending = false;
    modeAwaitingConfirmation = false;
    feedback.textContent = 'Mode not enabled: ' + e.message;
  } finally {
    modePostPending = false;
  }
}
function releaseInput() {
  clearInput();
  if (!autoEnabled && !localStop && !stopLatched) {
    postJson('/api/cmd', {vx:0, vy:0, wz:0}).catch(() => sendStop());
  }
}
document.querySelectorAll('button[data-cmd]').forEach(btn => {
  const [vx, vy, wz] = btn.dataset.cmd.split(',').map(Number);
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    if (!localStop && !stopLatched && !autoEnabled && !stopPending) {
      activeCmd = {vx, vy, wz};
      btn.classList.add('active');
    }
  });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach(name => {
    btn.addEventListener(name, e => {
      e.preventDefault();
      releaseInput();
    });
  });
});
document.getElementById('stopBtn').addEventListener('click', sendStop);
document.getElementById('toggleAuto').addEventListener('click', () => {
  return autoEnabled ? sendStop() : enableMode(true);
});
document.getElementById('resumeManual').addEventListener('click', () => enableMode(false));
window.addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (k === ' ') {
    e.preventDefault();
    return sendStop();
  }
  if (keyMap[k] && !localStop && !stopLatched && !autoEnabled && !stopPending && !e.repeat) {
    keys.add(k);
  }
});
window.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (keyMap[k]) {
    keys.delete(k);
    if (!keys.size) releaseInput();
  }
});
window.addEventListener('blur', () => {
  if (activeCmd || keys.size) sendStop();
  else clearInput();
});
setInterval(() => {
  if (localStop || stopLatched || stopPending || autoEnabled || !controlToken) return;
  let cmd = activeCmd;
  if (!cmd && keys.size) {
    let vx = 0, vy = 0, wz = 0;
    keys.forEach(k => {
      vx += keyMap[k][0];
      vy += keyMap[k][1];
      wz += keyMap[k][2];
    });
    cmd = {vx, vy, wz};
  }
  if (cmd) postJson('/api/cmd', cmd).catch(() => sendStop());
}, 100);

function drawArena(s) {
  const a = s.arena || {width_m:1.165, height_m:0.7, zone_max_x_m:1.28,
                        zone_min_y_m:0.27, zone_max_y_m:0.44};
  const pad = 22;
  const scale = Math.min((canvas.width - pad * 2) / a.zone_max_x_m,
                         (canvas.height - pad * 2) / a.height_m);
  const toX = (x) => pad + x * scale;
  const toY = (y) => canvas.height - pad - y * scale;

  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Main arena floor and border
  ctx.strokeStyle = '#64748b';
  ctx.lineWidth = 2;
  ctx.strokeRect(toX(0), toY(a.height_m), a.width_m * scale, a.height_m * scale);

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
    ctx.fillStyle = cubeColors[c.color] || '#cbd5e1';
    ctx.fillRect(cx - 5, cy - 5, 10, 10);
    if (c.id === s.target_cube_id) {
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2;
      ctx.strokeRect(cx - 7, cy - 7, 14, 14);
    }
    ctx.fillStyle = '#e2e8f0';
    ctx.font = '10px monospace';
    ctx.fillText('#' + c.id, cx + 7, cy + 3);
  });

  // Draw robot helper (position + heading arrow)
  function drawBot(p, color, label) {
    if (!p) return;
    const rx = toX(p.x), ry = toY(p.y);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(rx, ry, 11, 0, Math.PI * 2);
    ctx.stroke();
    const ax = rx + Math.cos(p.theta_rad) * 18;
    const ay = ry - Math.sin(p.theta_rad) * 18;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(ax, ay);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(ax, ay, 3, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '10px sans-serif';
    ctx.fillText(label, rx - 14, ry - 14);
  }
  drawBot(s.peer_pose, '#a855f7', 'peer');
  drawBot(s.own_pose, '#22c55e', s.robot_name);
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
    return '<div class="cube-row">'
      + '<span><i class="dot" style="background:' + col + '"></i>#' + c.id
      + ' ' + c.color + star + '</span>'
      + '<span>(' + c.x.toFixed(2) + ' m, ' + c.y.toFixed(2) + ' m)</span></div>';
  }).join('');
}

setInterval(async () => {
  const generation = uiGeneration;
  const pollSequence = ++statusPollSequence;
  const tokenAtRequest = controlToken;
  try {
    const r = await fetch('/api/status');
    const s = await r.json();
    if (generation !== uiGeneration || tokenAtRequest !== controlToken
        || pollSequence <= lastAppliedStatusSequence) return;
    if (stopPending || modePostPending) return;
    lastAppliedStatusSequence = pollSequence;
    controlToken = s.control_token;
    stopLatched = !!s.stop_latched;
    modePending = !!s.mode_pending;
    autoEnabled = !!s.auto_enabled && !stopLatched && !modePending;
    if (stopLatched || modePending) localStop = true;
    if (modeAwaitingConfirmation) {
      if (modePending) {
        feedback.textContent = 'Mode pending; awaiting controller validation.';
      } else {
        modeAwaitingConfirmation = false;
        localStop = stopLatched;
        feedback.textContent = stopLatched
          ? 'Mode not enabled: ' + (s.mode_result || s.safety_stop_reason || 'rejected')
          : 'Mode enabled explicitly by controller';
      }
    }
    document.getElementById('safetyStopVal').textContent = s.safety_stop_reason || '';
    document.getElementById('robot').textContent = s.robot_name.toUpperCase();
    const badge = document.getElementById('modeBadge');
    badge.textContent = modePending ? 'PENDING'
      : (stopLatched ? 'STOPPED' : (autoEnabled ? 'AUTO' : 'MANUAL'));
    badge.className = 'badge ' + (autoEnabled ? 'auto' : '');
    const btn = document.getElementById('toggleAuto');
    btn.disabled = modePending || modePostPending;
    document.getElementById('resumeManual').disabled = modePending || modePostPending;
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


class CollectorWebServer:
    """Runs a background HTTP server for manual teleop and live arena monitoring."""

    def __init__(
        self,
        *,
        host: str = DEFAULT_WEB_HOST,
        port: int = DEFAULT_WEB_PORT,
        get_status: Callable[[], dict[str, Any]],
        on_cmd: Callable[[float, float, float], None],
        on_mode: Callable[[bool], int | None],
        on_stop: Callable[[], None],
    ) -> None:
        """Binds the HTTP server and starts a daemon thread to serve requests."""
        self._stop_gate = StopGate(on_stop=on_stop, on_mode=on_mode, on_cmd=on_cmd)
        self._get_status = get_status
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

    def latch_stop(self) -> ControlStatus:
        """Shares the HTTP latch with onboard safety trips and invalidates queued requests."""
        return self._stop_gate.stop()

    def complete_mode(self, request_id: int, commit: Callable[[], bool]) -> bool:
        """Acknowledges a queued mode only after control-owner validation."""
        return self._stop_gate.complete_mode(request_id, commit)

    def close(self) -> None:
        """Stops the HTTP server cleanly."""
        self._server.shutdown()
        self._server.server_close()

    def _build_handler(self) -> type[BaseHTTPRequestHandler]:
        """Creates a request handler bound to this server's callbacks."""
        server = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                if self.path == "/":
                    payload = INDEX_HTML.encode("utf-8")
                    self._send_bytes(payload, "text/html; charset=utf-8")
                    return

                if self.path == "/api/status":
                    payload = json.dumps(
                        dict(server._get_status(), **server._stop_gate.status())
                    ).encode("utf-8")
                    self._send_bytes(payload, "application/json")
                    return

                self.send_error(HTTPStatus.NOT_FOUND)

            def do_POST(self) -> None:  # noqa: N802
                server._dispatch_post(self)

            def _send_bytes(
                self,
                payload: bytes,
                content_type: str,
            ) -> None:
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)

        return _Handler

    def _control_request(self, path: str, data: dict[str, Any]) -> ControlStatus:
        """Validates requests before allowing a callback to touch motion state."""
        token = data.get("control_token")
        if path == "/api/stop":
            return self._stop_gate.stop()
        if path == "/api/cmd":
            values = tuple(float(data.get(key, 0)) for key in ("vx", "vy", "wz"))
            if not all(math.isfinite(value) for value in values):
                raise ValueError("Non-finite velocity")
            if not token and not any(values):
                return self._stop_gate.stop()
            return self._stop_gate.command(*values, token=token)
        if path == "/api/mode":
            auto = data.get("auto")
            if not isinstance(auto, bool):
                raise ValueError("Mode must be boolean")
            if not token and not auto:
                return self._stop_gate.stop()
            return self._stop_gate.mode(auto, token)
        raise LookupError(path)

    def _dispatch_post(self, handler: BaseHTTPRequestHandler) -> None:
        """Converts control validation and hardware failures into explicit HTTP errors."""
        try:
            length = int(handler.headers.get("Content-Length", "0"))
            if not 0 <= length <= MAX_CONTROL_BODY_BYTES:
                raise ValueError("Invalid control request size")
            data = json.loads(handler.rfile.read(length) or b"{}")
            if not isinstance(data, dict):
                raise ValueError("Control request must be an object")
            result = self._control_request(handler.path, data)
            handler._send_bytes(json.dumps(result).encode(), "application/json")
        except PermissionError:
            handler.send_error(HTTPStatus.CONFLICT)
        except (ValueError, TypeError):
            handler.send_error(HTTPStatus.BAD_REQUEST)
        except LookupError:
            handler.send_error(HTTPStatus.NOT_FOUND)
        except Exception:
            handler.send_error(HTTPStatus.SERVICE_UNAVAILABLE)
