"""Panel web de Perry: control de flota, seguimiento en vivo, arbitraje de zona y calibración.

  py audit_web.py     -> abrir http://localhost:8000  (o http://IP-de-la-PC:8000 desde un teléfono)

Fase 5:
- Muestra en vivo el estado de Perry (FREE, RECEIVING, SCANNING, PICKING, DROPPING, BLOCKED, STOP),
  el ocupante de la zona, los contadores delivered_total / sorted_total y el estado de Ferb y Phineas.
- Inicia automáticamente la clasificación al recibir /zone/release (auto_sort_on_release: true).
- Auto-despeje en estado BLOCKED: si la cámara ve 0 cubos durante 3 s, verifica reposo y pasa a FREE.
- Botones de operador: Habilitar Zona (FREE) y Bloquear Zona (STOP).
- Integración transparente con ROS 2 si rclpy está disponible (vía ros_node.py).
"""
import copy
import json
import os
import re
import threading
import time
from collections import deque
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import cv2
import yaml

from audit import draw_plan
import box_calibration as boxcal
from reach import ensure_parked, go_rest, is_energized, move_via_top
from planner import sortable
from ros_node import start_ros_node, get_fleet_state, update_robot_state
from settle import Settler
from sort_cubes import Log, count_waiting, open_arm, sort_loop
from vision import TopCamera, zone_is_clear
from zone_arbiter import PerryState, ZoneArbiter

YAML = HERE / "config" / "arm.yaml"
PORT = 8000

PAGE = """<!doctype html>
<html lang="es">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Perry • Control de Flota y Visión</title>
  <link rel="preconnect" href="https://fonts.googleapis.com">
  <link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
  <link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&family=JetBrains+Mono:wght@400;500&display=swap" rel="stylesheet">
  <style>
    :root {
      --bg: #0d1117;
      --card-bg: rgba(22, 27, 34, 0.85);
      --card-border: rgba(255, 255, 255, 0.08);
      --text: #e6edf3;
      --text-muted: #8b949e;
      --accent: #58a6ff;
      --green: #238636;
      --green-glow: #2ea043;
      --red: #da3633;
      --orange: #d29922;
      --purple: #a371f7;
      --blue: #1f6feb;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: 'Inter', -apple-system, BlinkMacSystemFont, sans-serif;
      background: var(--bg);
      color: var(--text);
      padding: 16px;
      min-height: 100vh;
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding-bottom: 14px;
      margin-bottom: 16px;
      border-bottom: 1px solid var(--card-border);
      flex-wrap: wrap;
      gap: 10px;
    }
    .brand {
      display: flex;
      align-items: center;
      gap: 12px;
    }
    .brand h1 {
      font-size: 20px;
      font-weight: 700;
      letter-spacing: -0.02em;
    }
    .brand span {
      font-size: 13px;
      color: var(--text-muted);
      background: rgba(255, 255, 255, 0.05);
      padding: 3px 8px;
      border-radius: 12px;
      border: 1px solid var(--card-border);
    }
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(280px, 1fr));
      gap: 14px;
      margin-bottom: 16px;
    }
    .card {
      background: var(--card-bg);
      border: 1px solid var(--card-border);
      border-radius: 10px;
      padding: 14px;
      backdrop-filter: blur(8px);
      box-shadow: 0 4px 12px rgba(0, 0, 0, 0.25);
    }
    .card-title {
      font-size: 13px;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.05em;
      color: var(--text-muted);
      margin-bottom: 10px;
      display: flex;
      justify-content: space-between;
      align-items: center;
    }
    .badge {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      padding: 4px 10px;
      border-radius: 20px;
      font-size: 12px;
      font-weight: 600;
      letter-spacing: 0.02em;
    }
    .badge-dot {
      width: 7px;
      height: 7px;
      border-radius: 50%;
    }
    .st-FREE { background: rgba(46, 160, 67, 0.2); color: #3fb950; border: 1px solid rgba(46, 160, 67, 0.4); }
    .st-FREE .badge-dot { background: #3fb950; box-shadow: 0 0 6px #3fb950; }
    .st-RECEIVING { background: rgba(56, 139, 253, 0.2); color: #58a6ff; border: 1px solid rgba(56, 139, 253, 0.4); }
    .st-RECEIVING .badge-dot { background: #58a6ff; box-shadow: 0 0 6px #58a6ff; }
    .st-SCANNING { background: rgba(163, 113, 247, 0.2); color: #bc8cff; border: 1px solid rgba(163, 113, 247, 0.4); }
    .st-SCANNING .badge-dot { background: #bc8cff; }
    .st-PICKING, .st-DROPPING { background: rgba(210, 153, 34, 0.2); color: #d29922; border: 1px solid rgba(210, 153, 34, 0.4); }
    .st-PICKING .badge-dot, .st-DROPPING .badge-dot { background: #d29922; }
    .st-BLOCKED { background: rgba(248, 81, 73, 0.2); color: #f85149; border: 1px solid rgba(248, 81, 73, 0.4); }
    .st-BLOCKED .badge-dot { background: #f85149; box-shadow: 0 0 6px #f85149; }
    .st-STOP { background: rgba(110, 118, 129, 0.2); color: #8b949e; border: 1px solid rgba(110, 118, 129, 0.4); }
    .st-STOP .badge-dot { background: #8b949e; }
    .metrics {
      display: flex;
      gap: 14px;
      margin-top: 10px;
    }
    .metric {
      flex: 1;
      background: rgba(0, 0, 0, 0.25);
      border-radius: 6px;
      padding: 8px 10px;
      border: 1px solid rgba(255, 255, 255, 0.04);
    }
    .metric-val {
      font-size: 18px;
      font-weight: 700;
      color: #fff;
    }
    .metric-lbl {
      font-size: 11px;
      color: var(--text-muted);
      margin-top: 2px;
    }
    .controls {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
      margin-bottom: 16px;
      background: var(--card-bg);
      border: 1px solid var(--card-border);
      border-radius: 10px;
      padding: 12px;
    }
    button {
      font-family: inherit;
      font-size: 13px;
      font-weight: 600;
      padding: 8px 14px;
      border-radius: 6px;
      border: 1px solid transparent;
      cursor: pointer;
      display: inline-flex;
      align-items: center;
      gap: 6px;
      transition: all 0.15s ease;
    }
    button:hover { opacity: 0.9; transform: translateY(-1px); }
    button:active { transform: translateY(0); }
    .btn-green { background: #238636; color: #fff; border-color: rgba(255, 255, 255, 0.1); }
    .btn-blue { background: #1f6feb; color: #fff; border-color: rgba(255, 255, 255, 0.1); }
    .btn-red { background: #da3633; color: #fff; border-color: rgba(255, 255, 255, 0.1); }
    .btn-amber { background: #d29922; color: #000; border-color: rgba(255, 255, 255, 0.1); }
    .btn-dark { background: #21262d; color: var(--text); border: 1px solid var(--card-border); }
    .btn-outline { background: transparent; color: var(--text); border: 1px solid var(--card-border); }
    .tabs {
      display: flex;
      gap: 6px;
      margin-bottom: 12px;
    }
    .tab-btn {
      background: rgba(255, 255, 255, 0.04);
      color: var(--text-muted);
      border: 1px solid var(--card-border);
      padding: 8px 16px;
      border-radius: 6px;
    }
    .tab-btn.active {
      background: var(--accent);
      color: #0d1117;
      font-weight: 700;
      border-color: var(--accent);
    }
    .views {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(340px, 1fr));
      gap: 14px;
      margin-bottom: 14px;
    }
    .img-box {
      background: #000;
      border: 1px solid var(--card-border);
      border-radius: 8px;
      overflow: hidden;
      aspect-ratio: 4/3;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    .img-box img, .img-box canvas {
      width: 100%;
      height: 100%;
      object-fit: contain;
    }
    #log {
      background: #05070a;
      border: 1px solid var(--card-border);
      border-radius: 8px;
      padding: 12px;
      font-family: 'JetBrains Mono', monospace;
      font-size: 12px;
      height: 200px;
      overflow-y: auto;
      white-space: pre-wrap;
      color: #c9d1d9;
      line-height: 1.5;
    }
    #toast {
      position: fixed;
      bottom: 20px;
      right: 20px;
      background: #1f6feb;
      color: #fff;
      padding: 10px 16px;
      border-radius: 8px;
      font-size: 13px;
      font-weight: 500;
      box-shadow: 0 6px 16px rgba(0,0,0,0.5);
      display: none;
      z-index: 100;
    }
  </style>
</head>
<body>
  <header>
    <div class="brand">
      <h1>Perry</h1>
      <span>Brazo 5 DOF • Árbitro de Zona</span>
      <span id="ros-tag" style="display:none">ROS 2 Conectado</span>
    </div>
    <div id="sub-status" style="font-size: 13px; color: var(--text-muted);">Iniciando panel...</div>
  </header>

  <!-- Métricas de Perry y Flota -->
  <div class="grid">
    <!-- Tarjeta de Perry -->
    <div class="card">
      <div class="card-title">
        <span>Estado de Perry</span>
        <div id="perry-badge" class="badge st-STOP"><div class="badge-dot"></div><span id="perry-state">STOP</span></div>
      </div>
      <div style="font-size: 14px; margin-bottom: 8px;">
        Ocupante Zona: <strong id="perry-occ" style="color:#58a6ff;">perry</strong>
      </div>
      <div class="metrics">
        <div class="metric">
          <div class="metric-val" id="cnt-sorted">0</div>
          <div class="metric-lbl">Clasificados (Perry)</div>
        </div>
        <div class="metric">
          <div class="metric-val" id="cnt-delivered">0</div>
          <div class="metric-lbl">Entregados (Carros)</div>
        </div>
        <div class="metric">
          <div class="metric-val" id="perry-park">--</div>
          <div class="metric-lbl">Reposo Físico</div>
        </div>
      </div>
    </div>

    <!-- Tarjeta de Ferb (Amarillos) -->
    <div class="card" style="border-top: 3px solid #e3b341;">
      <div class="card-title">
        <span>Ferb (Recolector)</span>
        <div id="ferb-badge" class="badge st-STOP"><div class="badge-dot"></div><span id="ferb-state">Offline</span></div>
      </div>
      <div style="font-size: 13px; color: var(--text-muted); margin-bottom: 6px;">
        Carga: <strong id="ferb-carrying" style="color:var(--text);">No</strong>
      </div>
      <div class="metrics">
        <div class="metric">
          <div class="metric-val" id="ferb-delivered">0</div>
          <div class="metric-lbl">Entregas reportadas</div>
        </div>
        <div class="metric">
          <div class="metric-val" id="ferb-seen">--</div>
          <div class="metric-lbl">Último contacto</div>
        </div>
      </div>
    </div>

    <!-- Tarjeta de Phineas (Azules) -->
    <div class="card" style="border-top: 3px solid #58a6ff;">
      <div class="card-title">
        <span>Phineas (Recolector)</span>
        <div id="phineas-badge" class="badge st-STOP"><div class="badge-dot"></div><span id="phineas-state">Offline</span></div>
      </div>
      <div style="font-size: 13px; color: var(--text-muted); margin-bottom: 6px;">
        Carga: <strong id="phineas-carrying" style="color:var(--text);">No</strong>
      </div>
      <div class="metrics">
        <div class="metric">
          <div class="metric-val" id="phineas-delivered">0</div>
          <div class="metric-lbl">Entregas reportadas</div>
        </div>
        <div class="metric">
          <div class="metric-val" id="phineas-seen">--</div>
          <div class="metric-lbl">Último contacto</div>
        </div>
      </div>
    </div>
  </div>

  <!-- Barra de Acciones y Controles de Zona -->
  <div class="controls">
    <button class="btn-green" onclick="postAction('/enable_zone', 'Habilitando zona...')">&#10004; Habilitar Zona (FREE)</button>
    <button class="btn-red" onclick="postAction('/block_zone', 'Bloqueando zona...')">&#9940; Bloquear Zona (STOP)</button>
    <div style="width: 1px; height: 28px; background: var(--card-border); margin: 0 4px;"></div>
    <select id="color" title="Qué cubos clasificar en el próximo Iniciar o Paso a paso"
            style="height: 34px; border-radius: 6px; padding: 0 8px;">
      <option value="">Todos los colores</option>
      {{COLOR_OPTIONS}}
    </select>
    <button class="btn-blue" onclick="start('run')">&#9654; Iniciar</button>
    <button class="btn-dark" onclick="start('amarillo')">&#9654; Todo al Amarillo</button>
    <button class="btn-outline" onclick="start('look')">&#128065; Solo Mirar</button>
    <button class="btn-outline" onclick="start('step')">&#128099; Paso a Paso</button>
    <button class="btn-outline" onclick="if(confirm('Prueba de precisión: dejá UN solo cubo en la zona. ¿Empezar?'))start('precision')">&#127919; Prueba de precisión</button>
    <button id="btn-go" class="btn-amber" style="display:none;" onclick="postAction('/go')">&#10004; Ejecutar Paso</button>
    <button class="btn-red" onclick="postAction('/stop', 'Cancelando...')">&#9209; Cancelar Ciclo</button>
  </div>

  <!-- Pestañas de Visualización -->
  <div class="tabs">
    <button id="t1" class="tab-btn active" onclick="tab('seg')">Seguimiento en Vivo</button>
    <button id="t2" class="tab-btn" onclick="tab('cal')">Calibrar Cámara Cenital</button>
    <button id="t3" class="tab-btn" onclick="tab('box')">Calibrar Cajas</button>
  </div>

  <!-- Contenedor Seguimiento -->
  <div id="seg">
    <div class="views">
      <div>
        <div style="font-size: 12px; font-weight: 600; color: var(--text-muted); margin-bottom: 6px;">CÁMARA CENITAL (EN VIVO)</div>
        <div class="img-box"><img id="live" alt="Live Camera"></div>
      </div>
      <div>
        <div style="font-size: 12px; font-weight: 600; color: var(--text-muted); margin-bottom: 6px;">PLANIFICACIÓN Y DECISIÓN</div>
        <div class="img-box"><img id="plan" alt="Planner Decision"></div>
      </div>
    </div>
    <div style="font-size: 12px; font-weight: 600; color: var(--text-muted); margin-bottom: 6px;">REGISTRO DEL SISTEMA</div>
    <div id="log"></div>
  </div>

  <!-- Contenedor Calibración -->
  <div id="cal" style="display:none">
    <div class="card" style="margin-bottom: 12px;">
      <p style="font-size: 13px; line-height: 1.5; margin-bottom: 10px;">
        Verifica que el brazo esté fuera de la vista (en <code>vista</code>). Haz clic en las 4 esquinas de la hoja milimetrada en este orden:<br>
        <strong>1. Lejana izquierda &rarr; 2. Lejana derecha &rarr; 3. Cercana derecha &rarr; 4. Cercana izquierda</strong>
      </p>
      <div style="display:flex; gap: 8px;">
        <button class="btn-outline" onclick="pts=[];drawc()">Repetir Selección</button>
        <button class="btn-green" onclick="savec()">Guardar en arm.yaml</button>
      </div>
    </div>
    <div class="img-box" style="aspect-ratio: auto; min-height: 400px;">
      <canvas id="cv"></canvas>
    </div>
    <div id="cmsg" style="margin-top: 8px; font-size: 13px; color: var(--accent);"></div>
  </div>

  <!-- Contenedor Calibrar Cajas -->
  <div id="box" style="display:none">
    <div class="card" style="margin-bottom: 12px;">
      <p style="font-size: 13px; line-height: 1.5; margin-bottom: 10px;">
        El brazo se mueve: mano en la fuente. Solo con el ciclo detenido.
      </p>
      <div style="display:flex; gap: 8px; flex-wrap: wrap; margin-bottom: 10px;">
        <select id="box-name">
          <option value="amarillo">Caja amarilla</option>
          <option value="verde">Caja verde</option>
        </select>
        <button class="btn-outline" onclick="boxGoto()">Ir a la pose guardada</button>
        <button class="btn-outline" onclick="boxPost('/box/rest', {})">Volver al reposo</button>
      </div>
      <div id="box-joints"></div>
      <div style="display:flex; gap: 8px; margin-top: 10px;">
        <button class="btn-green" onclick="boxSave()">Guardar pose</button>
      </div>
    </div>
    <textarea id="box-out" readonly rows="6"
      style="width:100%; font-family: monospace; font-size: 12px;"></textarea>
  </div>

  <div id="toast"></div>

  <script>
    let t = 'seg', pts = [], raw = new Image(), cv = document.getElementById('cv'), cx = cv.getContext('2d');

    function showToast(msg) {
      const el = document.getElementById('toast');
      el.textContent = msg;
      el.style.display = 'block';
      setTimeout(() => el.style.display = 'none', 3000);
    }

    function tab(x) {
      t = x;
      document.getElementById('seg').style.display = x === 'seg' ? 'block' : 'none';
      document.getElementById('cal').style.display = x === 'cal' ? 'block' : 'none';
      document.getElementById('t1').className = x === 'seg' ? 'tab-btn active' : 'tab-btn';
      document.getElementById('t2').className = x === 'cal' ? 'tab-btn active' : 'tab-btn';
      document.getElementById('box').style.display = x === 'box' ? 'block' : 'none';
      document.getElementById('t3').className = x === 'box' ? 'tab-btn active' : 'tab-btn';
      boxPoll(x === 'box');
    }

    const BOX_JOINTS = ['base', 'hombro', 'codo', 'muneca', 'giro'];
    const BOX_STEPS = [-50, -10, 10, 50];
    const BOX_POLL_MS = 1500;
    let boxTimer = null;

    function boxLog(txt) { document.getElementById('box-out').value = txt; }

    function boxBuild() {
      document.getElementById('box-joints').innerHTML = BOX_JOINTS.map(j =>
        '<div style="display:flex; gap: 8px; align-items:center; margin-bottom: 6px;">' +
        '<span style="width: 70px;">' + j + '</span>' +
        '<strong id="box-us-' + j + '" style="width: 60px;">--</strong>' +
        BOX_STEPS.map(d => '<button class="btn-outline" onclick="boxJog(&quot;' + j + '&quot;,' + d + ')">' +
          (d > 0 ? '+' : '') + d + '</button>').join('') +
        '</div>').join('');
    }

    function boxPost(url, payload) {
      return fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload) })
        .then(r => r.text().then(txt => { boxLog(r.status + ' ' + txt); return r.ok; }))
        .catch(err => { boxLog('Error: ' + err); return false; });
    }

    function boxGoto() { boxPost('/box/goto', { name: document.getElementById('box-name').value }); }
    function boxJog(joint, delta) { boxPost('/box/jog', { joint: joint, delta_us: delta }); }
    function boxSave() {
      const sel = document.getElementById('box-name');
      const label = sel.options[sel.selectedIndex].text;
      if (confirm('Guardar la posición actual como pose de la ' + label + ' en arm.yaml?'))
        boxPost('/box/save', { name: sel.value });
    }

    function boxRefresh() {
      fetch('/box/state').then(r => r.json()).then(s => {
        if (s.error) { boxLog(s.error); return; }
        BOX_JOINTS.forEach(j => {
          document.getElementById('box-us-' + j).textContent = s.current ? s.current[j] : '--';
        });
        if (!s.energized) boxLog('El brazo no está energizado');
      }).catch(err => boxLog('Error: ' + err));
    }

    function boxPoll(on) {
      clearInterval(boxTimer);
      boxTimer = null;
      if (on) { boxRefresh(); boxTimer = setInterval(boxRefresh, BOX_POLL_MS); }
    }
    boxBuild();

    function postAction(url, msg) {
      if (msg) showToast(msg);
      fetch(url, { method: 'POST' }).then(r => r.text()).then(txt => {
        if (txt) showToast(txt);
      }).catch(err => showToast("Error: " + err));
    }

    function start(mode) {
      const color = document.getElementById('color').value;
      showToast("Iniciando: " + mode + (color ? " (solo " + color + ")" : ""));
      fetch('/start', { method: 'POST', body: mode + '|' + color }).then(r => r.text()).then(x => {
        if (x) showToast(x);
      }).catch(err => showToast("Error: " + err));
    }

    function drawc() {
      cv.width = raw.width; cv.height = raw.height;
      cx.drawImage(raw, 0, 0);
      cx.fillStyle = 'red'; cx.font = '16px sans-serif';
      pts.forEach((p, i) => {
        cx.beginPath(); cx.arc(p[0], p[1], 5, 0, 7); cx.fill();
        cx.fillText(i + 1, p[0] + 8, p[1] - 8);
      });
      if (pts.length > 1) {
        cx.strokeStyle = '#2ea043'; cx.lineWidth = 2;
        cx.beginPath(); cx.moveTo(...pts[0]);
        pts.forEach(p => cx.lineTo(...p));
        if (pts.length === 4) cx.closePath();
        cx.stroke();
      }
    }
    raw.onload = drawc;

    cv.onclick = e => {
      if (pts.length >= 4) return;
      const r = cv.getBoundingClientRect();
      pts.push([(e.clientX - r.left) * cv.width / r.width, (e.clientY - r.top) * cv.height / r.height]);
      drawc();
    };

    function savec() {
      if (pts.length !== 4) { alert('Debes marcar exactamente las 4 esquinas'); return; }
      fetch('/corners', { method: 'POST', body: JSON.stringify(pts) }).then(r => r.text()).then(x => {
        document.getElementById('cmsg').textContent = x;
        pts = [];
        tab('seg');
      });
    }

    // Actualización periódica en vivo
    setInterval(() => {
      const q = '?t=' + Date.now();
      if (t === 'seg') {
        document.getElementById('live').src = '/live.jpg' + q;
        document.getElementById('plan').src = '/plan.jpg' + q;
      } else if (pts.length === 0) {
        raw.src = '/raw.jpg' + q;
      }

      fetch('/status').then(r => r.json()).then(s => {
        // Estado general
        document.getElementById('sub-status').textContent = (s.running ? 'EN EJECUCIÓN: ' : 'Detenido: ') + s.status;
        document.getElementById('btn-go').style.display = s.waiting ? 'inline-flex' : 'none';

        // Perry Arbiter
        const arb = s.arbiter || {};
        const pBadge = document.getElementById('perry-badge');
        pBadge.className = 'badge st-' + (arb.state || 'STOP');
        document.getElementById('perry-state').textContent = arb.state || 'STOP';
        document.getElementById('perry-occ').textContent = arb.occupant ? arb.occupant : (arb.state === 'FREE' ? 'ZONA LIBRE ("")' : 'perry');
        document.getElementById('cnt-sorted').textContent = arb.sorted_total || 0;
        document.getElementById('cnt-delivered').textContent = arb.delivered_total || 0;
        document.getElementById('perry-park').textContent = arb.parked_ok ? 'OK' : 'No';

        // Ferb
        const fl = s.fleet || {};
        const ferb = fl.ferb || {};
        const fBadge = document.getElementById('ferb-badge');
        fBadge.className = 'badge st-' + (ferb.state === 'desconectado' ? 'STOP' : 'RECEIVING');
        document.getElementById('ferb-state').textContent = ferb.state || 'Offline';
        document.getElementById('ferb-carrying').textContent = ferb.carrying ? 'Sí' : 'No';
        document.getElementById('ferb-delivered').textContent = ferb.delivered || 0;
        document.getElementById('ferb-seen').textContent = ferb.updated_at > 0 ? Math.round(Date.now()/1000 - ferb.updated_at) + 's' : '--';

        // Phineas
        const phin = fl.phineas || {};
        const phBadge = document.getElementById('phineas-badge');
        phBadge.className = 'badge st-' + (phin.state === 'desconectado' ? 'STOP' : 'RECEIVING');
        document.getElementById('phineas-state').textContent = phin.state || 'Offline';
        document.getElementById('phineas-carrying').textContent = phin.carrying ? 'Sí' : 'No';
        document.getElementById('phineas-delivered').textContent = phin.delivered || 0;
        document.getElementById('phineas-seen').textContent = phin.updated_at > 0 ? Math.round(Date.now()/1000 - phin.updated_at) + 's' : '--';

        // Log consola
        const l = document.getElementById('log');
        const atEnd = l.scrollTop + l.clientHeight >= l.scrollHeight - 10;
        l.textContent = (s.log || []).join('\\n');
        if (atEnd) l.scrollTop = l.scrollHeight;
      }).catch(e => console.warn(e));
    }, 700);
  </script>
</body>
</html>"""


class S:
    """Estado compartido entre el servidor HTTP, la cámara, el árbitro y el ciclo de control."""
    lock = threading.Lock()
    live = plan = raw = None
    log = deque(maxlen=300)
    status = "listo"
    running = False
    stop = threading.Event()
    go = threading.Event()
    waiting = False
    cfg = None
    cam = None
    arbiter = None
    ros_node = None
    last_blocked_check = 0.0
    settle = None        # Settler activo mientras Perry está en ASENTANDO
    prev_frame = None    # cuadro anterior, para saber si la escena está quieta


def jpg(img):
    return cv2.imencode(".jpg", img)[1].tobytes()


class CurrentCamera:
    """La cámara que el panel tiene abierta AHORA. El ciclo la usa a través de esto: si el panel la reabre,
    el ciclo no se queda con la vieja (06-11: planificaba sobre un cuadro congelado)."""

    def __init__(self, wait_s=5.0):
        self.wait_s = wait_s

    def __getattr__(self, name):
        t0 = time.time()
        while S.cam is None:
            if time.time() - t0 > self.wait_s:
                raise RuntimeError("la cámara cenital no está abierta")
            time.sleep(0.1)
        return getattr(S.cam, name)


def camera_changed(old, new):
    """¿Hay que reabrir la cámara? Solo si cambió su configuración, no por cada corrida."""
    return old["camera"] != new["camera"]


def fleet_step(now, frame, launch):
    """Después de que un carro devuelve la llave: ASENTANDO y recién después el ciclo (launch()).

    El árbitro queda en SCANNING (occupant = "perry"): los carros esperan afuera mientras tanto.
    """
    st = S.cfg["settle"]
    still = S.prev_frame is not None and float(cv2.absdiff(S.prev_frame, frame).mean()) <= st["still_tol"]
    S.prev_frame = frame
    if S.arbiter.trigger_sort:
        S.arbiter.consume_trigger_sort()
        if not S.cfg.get("auto_sort_on_release", True):
            pass
        elif S.running:
            S.log.append("[AUTO] Perry ya en marcha; atenderá el cubo en el siguiente ciclo.")
        else:
            S.settle = Settler(now, st["min_s"], st["max_s"])
            S.status = "ASENTANDO: esperando zona despejada y quieta"
            S.log.append("[ASENTANDO] Un carro devolvió la llave. Espero zona despejada y quieta antes de mover el brazo.")
    if S.settle is None or S.running:
        return
    result = S.settle.update(now, clear=zone_is_clear(frame, S.cfg), still=still)
    if result == "go":
        S.settle = None
        S.log.append("[AUTO] Zona despejada y quieta. Lanzando ciclo de clasificación...")
        launch()
    elif result == "blocked":
        reason = S.settle.reason
        S.settle = None
        S.arbiter.set_state(PerryState.BLOCKED, carrying=False)
        S.status = "ZONA CERRADA: " + reason
        S.log.append(f"[ASENTANDO] {reason}. Zona cerrada (BLOCKED): revisar la mesa.")


def manual_zone_clearance(camera: TopCamera | None, cfg: dict) -> tuple[int, str] | None:
    """Checks cubes and large objects on one fresh raw frame, without moving the arm.

    TopCamera.frame preserves the existing capture-age/stopped-camera contract.
    Missing or invalid perception is not an empty zone. This image heuristic is
    not an authoritative robot-footprint occupancy measurement.
    """
    if camera is None:
        return 503, "La cámara cenital no está lista."
    try:
        frame = camera.frame()
        if frame is None:
            raise RuntimeError("Missing camera frame")
        cubes, _ = camera.find_cubes(frame)
        if len(cubes) > 0:
            return 400, f"No se puede habilitar: aún quedan {len(cubes)} cubos en la zona."
        if not zone_is_clear(frame, cfg):
            return 400, "No se puede habilitar: hay un objeto grande en la zona."
    except Exception as error:
        return 503, f"No se puede verificar una imagen actual de la zona: {error}"
    return None


def blocked_can_reopen(frame, cubes):
    """La zona bloqueada se reabre sola solo sin cubos Y sin objeto grande (un carro no se ve como cubo)."""
    # los cubos sin caja (rojos) no traban la zona: se retiran a mano
    return not any(sortable(S.cfg, k) for k in cubes) and zone_is_clear(frame, S.cfg)


def camera_loop():
    """Mantiene la cámara cenital abierta, actualiza streams y ejecuta chequeos automáticos."""
    while True:
        cfg = S.cfg
        opened = copy.deepcopy(cfg)   # antes de abrir: TopCamera anota en cfg el índice que terminó usando
        try:
            with TopCamera(cfg) as cam:
                S.cam = cam
                # no cambiar la cámara en medio de un ciclo, ni reabrirla si su configuración no cambió
                while S.running or not camera_changed(opened, S.cfg):
                    if cam.cam.t_frame and time.time() - cam.cam.t_frame > 3.0:
                        raise RuntimeError("la cámara dejó de entregar cuadros; la reabro")
                    cubes, img = cam.find_cubes()
                    live = img if S.running else draw_plan(img, cam, cfg, cubes)
                    with S.lock:
                        S.live, S.raw = jpg(live), jpg(cam.frame())
                        if not S.running and S.plan is None:
                            S.plan = S.live

                    # 1. Chequeo de expiración de lease de carros
                    if S.arbiter.tick():
                        S.log.append("[LEASE] El turno del carro venció (60s). Zona liberada.")

                    # zona llena: cubos alcanzables esperando (no mientras un carro mete la pala: la ve como cubos)
                    if not S.running and S.settle is None and S.arbiter.state != PerryState.RECEIVING:
                        S.arbiter.set_zone_cubes(count_waiting(cfg, cubes))

                    # 2. Tras una entrega (/zone/release): ASENTANDO y recién después el ciclo
                    fleet_step(time.time(), cam.last_frame,
                               launch=lambda: threading.Thread(target=run_cycle, args=("run",), daemon=True).start())

                    # 3. Auto-recuperación de estado BLOCKED cada blocked_check_interval_s (3.0 s)
                    if not S.running and S.arbiter.state == PerryState.BLOCKED:
                        now = time.time()
                        interval = float(S.cfg.get("blocked_check_interval_s", 3.0))
                        if now - S.last_blocked_check >= interval:
                            S.last_blocked_check = now
                            if blocked_can_reopen(cam.last_frame, cubes):
                                S.log.append("[AUTO-DESPEJE] 0 cubos y sin objetos grandes en zona bloqueada. Verificando reposo físico...")
                                try:
                                    m_check = open_arm(cfg)
                                    try:
                                        if ensure_parked(m_check, cfg):
                                            S.arbiter.set_state(PerryState.FREE, carrying=False, parked_ok=True)
                                            S.status = "Zona despejada -> FREE"
                                            S.log.append("[AUTO-DESPEJE] Reposo verificado. Perry volvió a estado FREE.")
                                        else:
                                            S.arbiter.set_state(PerryState.STOP, carrying=False, parked_ok=False)
                                            S.log.append("[AUTO-DESPEJE] Falló verificación de reposo. Estado STOP.")
                                    finally:
                                        m_check.close()
                                except Exception as ex:
                                    S.log.append(f"[AUTO-DESPEJE Error] {ex}")

                    time.sleep(0.25)
            S.cam = None          # cerrada: el ciclo espera la nueva (CurrentCamera), no lee la vieja
        except Exception as e:
            S.cam = None
            S.status = f"cámara: {e}"
            time.sleep(2)


def wait_approval():
    """Modo paso a paso: espera el botón 'Ejecutar este paso' (o Cancelar)."""
    S.go.clear()
    S.waiting = True
    try:
        while not S.go.is_set() and not S.stop.is_set():
            time.sleep(0.1)
    finally:
        S.waiting = False


def parse_start(body):
    """Cuerpo de /start: "modo|color" (color vacío = todos). Devuelve (modo, [colores] o None)."""
    mode, _, color = body.partition("|")
    return mode, ([color] if color else None)


def color_options(cfg):
    """Las opciones del selector de color salen de los colores de arm.yaml (camera.colors)."""
    return "\n".join(f'<option value="{c}">Solo {c}</option>' for c in cfg["camera"]["colors"])


def run_cycle(body, operation_token=None):
    """Ejecuta el ciclo de clasificación en un hilo separado."""
    arbiter = S.arbiter
    token = operation_token if operation_token is not None else arbiter.begin_arm_cycle()
    if token is None:
        return
    S.running = True
    S.status = "arrancando"
    if operation_token is None:
        S.stop.clear()
    m = None
    try:
        if not arbiter.arm_operation_authorized(token):
            return
        mode, colors = parse_start(body)
        S.cfg = yaml.safe_load(YAML.read_text(encoding="utf-8"))
        cfg = S.cfg
        log = Log(cfg, sink=S.log.append,
                  image_sink=lambda name, img: name.startswith(("plan", "precision")) and setattr(S, "plan", jpg(img)))
        m = open_arm(cfg)
        if not arbiter.arm_operation_authorized(token):
            return
        if mode == "precision":
            from precision import precision_run
            precision_run(cfg, m, CurrentCamera(), log, stop=S.stop, status=lambda t: setattr(S, "status", t))
            return
        sort_loop(
            cfg, m, CurrentCamera(), log,
            run=(mode != "look"),
            to=("amarillo" if mode == "amarillo" else None),
            stop=S.stop,
            status=lambda t: setattr(S, "status", t),
            approve=wait_approval if mode == "step" else None,
            arbiter=S.arbiter,
            colors=colors,
        )
    except Exception as e:
        S.log.append(f"[ERROR] {e}")
        S.status = f"error: {e}"
        if S.arbiter:
            S.arbiter.set_state(PerryState.STOP, carrying=False, parked_ok=False)
    finally:
        try:
            if m:
                m.close()
        finally:
            S.running = False
            arbiter.end_arm_operation(token)


BOX_LOCK = threading.Lock()  # one serial-port session at a time for /box/* requests
BOX_BUSY_STATES = (PerryState.RECEIVING, PerryState.PICKING, PerryState.DROPPING)
HTTP_BAD_REQUEST, HTTP_FORBIDDEN, HTTP_NOT_FOUND = 400, 403, 404
HTTP_METHOD_NOT_ALLOWED, HTTP_CONFLICT, HTTP_SERVER_ERROR = 405, 409, 500
BOX_ACTIONS = ("state", "goto", "jog", "save", "rest")


class BoxError(Exception):
    """A /box/* request that must be answered with an HTTP error and a message."""

    def __init__(self, message, code=HTTP_BAD_REQUEST):
        super().__init__(message)
        self.code = code


def box_parse(body, key, allowed):
    """Returns (body[key], parsed JSON object), requiring the value to be in `allowed`."""
    try:
        data = json.loads(body) if body else {}
    except ValueError:
        raise BoxError("JSON inválido.")
    value = data.get(key) if isinstance(data, dict) else None
    if value not in allowed:
        raise BoxError(f"'{key}' desconocido: {value!r}.")
    return value, data


def box_read_current(m, cfg):
    """Current pulse (us) of the five joints, as read from the Maestro."""
    return {j: int(round(m.get_us(cfg["joints"][j]["channel"]))) for j in boxcal.JOINTS}


def box_action(path, body):
    """Runs one /box/* action against the arm and returns the JSON payload.

    Raises:
        BoxError: for validation, busy or not-energized refusals.
    """
    action = path[len("/box/"):]
    if action not in BOX_ACTIONS:
        raise BoxError("Ruta desconocida.", HTTP_NOT_FOUND)
    arg, data = None, {}
    if action in ("goto", "save"):
        arg, data = box_parse(body, "name", boxcal.BOX_POSES)
    elif action == "jog":
        arg, data = box_parse(body, "joint", boxcal.JOINTS)
    cfg = S.cfg
    with BOX_LOCK:
        if S.running or (S.arbiter and S.arbiter.state in BOX_BUSY_STATES):
            raise BoxError("No se puede calibrar con el ciclo en marcha.", HTTP_CONFLICT)
        try:
            m = open_arm(cfg)
        except Exception as e:
            raise BoxError(f"Error de comunicación con la Maestro: {e}", HTTP_SERVER_ERROR)
        try:
            energized = is_energized(m, cfg)
            if action == "state":
                return {
                    "running": S.running,
                    "energized": energized,
                    "boxes": {n: cfg["poses"][k] for n, k in boxcal.BOX_POSES.items()},
                    "current": box_read_current(m, cfg) if energized else None,
                }
            if not energized:
                raise BoxError("El brazo no está energizado", HTTP_CONFLICT)
            return box_move(m, cfg, action, arg, data)
        finally:
            m.close()


def box_move(m, cfg, action, arg, data):
    """The moving/saving part of box_action; the arm is already open and energized."""
    tag = f"[{time.strftime('%H:%M:%S')}] [CAJAS]"
    if action == "goto":
        pose = dict(cfg["poses"][boxcal.BOX_POSES[arg]])
        move_via_top(m, cfg, pose, precise_base=False)
        S.log.append(f"{tag} ir a la pose guardada de {arg}")
        return {"ok": True, "current": box_read_current(m, cfg)}
    if action == "rest":
        go_rest(m, cfg)
        S.log.append(f"{tag} volver al reposo")
        return {"ok": True, "current": box_read_current(m, cfg)}
    if action == "jog":
        delta = data.get("delta_us")
        if isinstance(delta, bool) or not isinstance(delta, (int, float)):
            raise BoxError("'delta_us' debe ser un número.")
        spec = cfg["joints"][arg]
        try:
            current = m.get_us(spec["channel"])
            target, clamped = boxcal.jog_target(current, delta, spec["min"], spec["max"])
        except ValueError as e:
            raise BoxError(str(e))
        m.set_us(spec["channel"], target)
        m.wait()
        S.log.append(f"{tag} {arg} {delta:+g} us -> {target:.0f}")
        return {"ok": True, "joint": arg, "us": int(round(target)), "was_clamped": clamped}
    pulses = box_read_current(m, cfg)
    limits = {j: (cfg["joints"][j]["min"], cfg["joints"][j]["max"]) for j in boxcal.JOINTS}
    bad = [j for j in boxcal.JOINTS if pulses[j] <= 0]
    bad += boxcal.check_pose_in_limits(pulses, limits)
    if bad:
        raise BoxError(f"No se guarda: lectura fuera de límites en {', '.join(bad)}.", HTTP_CONFLICT)
    new_text = boxcal.replace_pose_line(
        YAML.read_text(encoding="utf-8"),
        boxcal.BOX_POSES[arg],
        pulses,
        time.strftime("%Y-%m-%d"),
    )
    YAML.write_text(new_text, encoding="utf-8")
    S.cfg = yaml.safe_load(YAML.read_text(encoding="utf-8"))
    S.log.append(f"{tag} pose de {arg} guardada: {pulses}")
    return {"ok": True, "saved": pulses}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def box_request(self, body="", method="GET"):
        """Serves /box/* (loopback only: they move the arm and write the config).

        Only /box/state may be read with GET; every other action needs a JSON POST from the
        panel's own origin, so a foreign web page cannot trigger it (CSRF / DNS rebinding).
        """
        try:
            if not boxcal.is_loopback(self.client_address[0]):
                raise BoxError("Solo se permite desde localhost.", HTTP_FORBIDDEN)
            path = self.path.split("?")[0]
            if method == "GET" and path != "/box/state":
                raise BoxError("Usa POST.", HTTP_METHOD_NOT_ALLOWED)
            if method == "POST":
                self.check_same_origin()
            payload = box_action(self.path.split("?")[0], body)
            return self.send(json.dumps(payload).encode(), "application/json")
        except BoxError as e:
            err = {"error": str(e)}
            return self.send(json.dumps(err).encode(), "application/json", e.code)
        except Exception as e:
            err = {"error": f"Error inesperado: {e}"}
            return self.send(json.dumps(err).encode(), "application/json", HTTP_SERVER_ERROR)

    def check_same_origin(self):
        """Rejects a /box/* POST that is not JSON, or whose Host/Origin is not localhost."""
        ctype = self.headers.get("Content-Type", "").split(";")[0].strip().lower()
        if ctype != "application/json":
            raise BoxError("Hace falta Content-Type: application/json.", HTTP_FORBIDDEN)
        host = self.headers.get("Host", "")
        if host.rsplit(":", 1)[0] not in ("localhost", "127.0.0.1"):
            raise BoxError("Host no permitido.", HTTP_FORBIDDEN)
        origin = self.headers.get("Origin")
        if origin is not None and origin.split("://", 1)[-1] != host:
            raise BoxError("Origen no permitido.", HTTP_FORBIDDEN)

    def send(self, body, ctype="text/html; charset=utf-8", code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/box/"):
            return self.box_request(method="GET")
        for name in ("live", "plan", "raw"):
            if self.path.startswith(f"/{name}.jpg"):
                with S.lock:
                    data = getattr(S, name)
                return self.send(data or b"", "image/jpeg", 200 if data else 503)
        if self.path.startswith("/status"):
            payload = {
                "running": S.running,
                "status": S.status,
                "waiting": S.waiting,
                "log": list(S.log),
                "arbiter": S.arbiter.snapshot() if S.arbiter else {},
                "fleet": get_fleet_state(),
            }
            return self.send(json.dumps(payload).encode(), "application/json")
        self.send(PAGE.replace("{{COLOR_OPTIONS}}", color_options(S.cfg)).encode("utf-8"))

    def _enable_zone(self) -> None:
        """Verifies fresh visual clearance and arm parking without overriding ownership."""
        if S.running:
            return self.send("No se puede habilitar mientras Perry está en marcha.".encode(), code=400)
        arbiter = S.arbiter
        token = arbiter.begin_manual_enable()
        if token is None:
            return self.send(b"Zone reservation or active verification must finish first.", code=400)
        try:
            clearance_error = manual_zone_clearance(S.cam, S.cfg)
            if clearance_error is not None:
                code, message = clearance_error
                return self.send(message.encode(), code=code)
            if not arbiter.arm_operation_authorized(token):
                return self.send(b"Verification cancelled.", code=409)
            try:
                with open_arm(S.cfg) as m_enable:
                    if not arbiter.arm_operation_authorized(token):
                        return self.send(b"Verification cancelled.", code=409)
                    from reach import is_energized, energize_to_park
                    if not is_energized(m_enable, S.cfg):
                        energize_to_park(m_enable, S.cfg)
                    if not ensure_parked(m_enable, S.cfg):
                        arbiter.set_state(PerryState.STOP, carrying=False, parked_ok=False)
                        return self.send(
                            "Fallo físico: el brazo no está energizado o no llegó a vista.".encode(),
                            code=500,
                        )
            except Exception as error:
                return self.send(
                    f"Error de comunicación con la Maestro: {error}".encode(), code=500
                )
            # Parking can take time; do not enable from the earlier image alone.
            clearance_error = manual_zone_clearance(S.cam, S.cfg)
            if clearance_error is not None:
                code, message = clearance_error
                return self.send(message.encode(), code=code)
            if S.running or not arbiter.finish_manual_enable(token):
                return self.send(b"Zone state changed during verification; not enabled.", code=409)
            S.status = "Zona habilitada manualmente (FREE)"
            S.log.append("[OPERADOR] Zona habilitada: imagen actual despejada y reposo OK.")
            return self.send("Zona habilitada (FREE). Lista para recibir entregas de carros.".encode())
        finally:
            arbiter.cancel_manual_enable(token)

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get("Content-Length", 0) or 0)).decode()

        if self.path.startswith("/box/"):
            return self.box_request(body, "POST")

        # Iniciar ciclo
        if self.path == "/start":
            if S.running:
                return self.send("Ya está en marcha.".encode())
            if S.cam is None:
                return self.send("La cámara todavía no está lista.".encode())
            arbiter = S.arbiter
            token = arbiter.begin_arm_cycle()
            if token is None:
                return self.send(b"Arm operation or collector reservation is active.", code=409)
            started = False
            try:
                S.stop.clear()
                S.running = True
                threading.Thread(target=run_cycle, args=(body, token), daemon=True).start()
                started = True
                return self.send("Ciclo iniciado.".encode())
            except Exception as error:
                arbiter.set_state(PerryState.STOP, parked_ok=False)
                return self.send(f"Cannot start cycle: {error}".encode(), code=500)
            finally:
                if not started:
                    S.running = False
                    arbiter.end_arm_operation(token)

        # Modo paso a paso
        if self.path == "/go":
            S.go.set()
            return self.send(b"")

        # Cancelar
        if self.path == "/stop":
            who = self.client_address[0]
            S.log.append(f"[{time.strftime('%H:%M:%S')}] CANCELAR pedido desde {who}"
                         + ("" if S.running else " (no había ciclo en marcha: se ignora)"))
            print(f"[panel] CANCELAR desde {who}")
            if not S.running:
                return self.send("No hay ciclo en marcha.".encode())
            S.stop.set()
            S.arbiter.revoke_arm_operation()
            S.status = f"cancelando (pedido desde {who}): termina el movimiento y estaciona"
            return self.send("Cancelación solicitada.".encode())

        # Habilitar zona manualmente como FREE (Fase 5)
        if self.path == "/enable_zone":
            return self._enable_zone()

        # Bloquear zona manualmente en STOP (Fase 5)
        if self.path == "/block_zone":
            if S.running:
                S.stop.set()
            S.arbiter.set_state(PerryState.STOP, carrying=False, parked_ok=False)
            S.status = "Zona bloqueada por operador (STOP)"
            S.log.append("[OPERADOR] Zona bloqueada en estado STOP por el operador.")
            return self.send("Zona bloqueada (STOP). Entregas suspendidas.".encode())

        # Calibración de homografía
        if self.path == "/corners":
            if S.running:
                return self.send("No se puede calibrar con el ciclo en marcha.".encode())
            pts = json.loads(body)
            new = "corners_px: [" + ", ".join(f"[{u:.1f}, {v:.1f}]" for u, v in pts) + "]"
            YAML.write_text(re.sub(r"corners_px: \[\[.*?\]\]", new, YAML.read_text(encoding="utf-8"), count=1),
                            encoding="utf-8")
            S.cfg = yaml.safe_load(YAML.read_text(encoding="utf-8"))
            S.plan = None
            return self.send(f"Guardado: {new}. Revisá en Seguimiento que la zona coincida.".encode())

        # API ROS 2 Bridge: Solicitud de zona (/zone_request)
        if self.path == "/zone_request":
            try:
                data = json.loads(body) if body else {}
                robot = str(data.get("robot", "")).strip().lower()
                granted, holder, rem = S.arbiter.request_zone(robot) if S.arbiter else (False, "perry", 0.0)
                resp = {"granted": bool(granted), "holder": str(holder), "remaining_s": float(rem)}
                return self.send(json.dumps(resp).encode(), "application/json")
            except Exception as e:
                return self.send(json.dumps({"error": str(e)}).encode(), code=400)

        # API ROS 2 Bridge: Liberación de zona (/zone_release)
        if self.path == "/zone_release":
            try:
                data = json.loads(body) if body else {}
                robot = str(data.get("robot", "")).strip().lower()
                deliv = bool(data.get("delivered", False))
                color = str(data.get("color", "")).strip().lower()
                ok, count = S.arbiter.release_zone(robot, delivered=deliv, color=color) if S.arbiter else (False, 0)
                resp = {"ok": bool(ok), "count": int(count)}
                return self.send(json.dumps(resp).encode(), "application/json")
            except Exception as e:
                return self.send(json.dumps({"error": str(e)}).encode(), code=400)

        # API ROS 2 Bridge: Actualización de estado de carro (/robot_state)
        if self.path == "/robot_state":
            try:
                data = json.loads(body) if body else {}
                robot = str(data.get("robot", "")).strip().lower()
                update_robot_state(
                    robot_name=robot,
                    state=str(data.get("state", "desconectado")),
                    carrying=bool(data.get("carrying", False)),
                    delivered=int(data.get("delivered", 0)),
                    gate_closed=bool(data.get("gate_closed", False)),
                )
                return self.send(b'{"ok": true}', "application/json")
            except Exception as e:
                return self.send(json.dumps({"error": str(e)}).encode(), code=400)

        self.send(b"no", code=404)


def main():
    S.cfg = yaml.safe_load(YAML.read_text(encoding="utf-8"))
    fl = S.cfg["fleet"]
    S.arbiter = ZoneArbiter(initial_state=PerryState.STOP, full_cubes=fl["full_cubes"], queue_ttl_s=fl["queue_ttl_s"])

    # Iniciar nodo ROS 2 en background si rclpy está disponible
    S.ros_node = start_ros_node(S.arbiter)

    # Bucle de cámara cenital y supervisión
    threading.Thread(target=camera_loop, daemon=True).start()

    print(f"Panel web de Perry iniciado en http://localhost:{PORT}")
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
