// Modelibot web page: map, robot, waypoints (rosbridge, roslibjs) and camera (web_video_server).
//
// Addresses: the host serving the page, or ?ws=ws://<ip>:9090&video=http://<ip>:8080/...
// Topics:
//   /map                 nav_msgs/OccupancyGrid      slam_toolbox
//   /robot_pose          geometry_msgs/PoseStamped   robot_pose_publisher (TF map -> base_footprint)
//   /odometry/filtered   nav_msgs/Odometry           EKF: speeds
//   /plan                nav_msgs/Path               Nav2: planned path
//   /waypoints/goal, /waypoints/cancel, /waypoints/status    waypoint_bridge
//   /explore/status, /explore/resume                          explore
//   /e_stop              std_msgs/Bool               twist_mux lock
//   /robot_mode          std_msgs/String             robot_status: mode
//   /diagnostics         diagnostic_msgs/DiagnosticArray   robot_status (subsystems), twist_mux
//                        (driving source), controller_manager, EKF, Nav2...: all listed
// Service:
//   /slam_toolbox/reset  slam_toolbox/srv/Reset      new empty map
'use strict';

const params = new URLSearchParams(location.search);
const host = location.hostname || 'localhost';
const ROSBRIDGE_URL = params.get('ws') || `ws://${host}:9090`;
// config.js: videoPort (simulation: web_video_server is not on 8080, often taken on a PC)
const CONFIG = window.MODELIBOT_CONFIG || {};
const VIDEO_URL = params.get('video') ||
  `http://${host}:${CONFIG.videoPort || 8080}/stream?topic=/camera/image_raw&type=ros_compressed`;

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------- connection

const ros = new ROSLIB.Ros();
let connected = false;

function connect() {
  ros.connect(ROSBRIDGE_URL);
}

ros.on('connection', () => {
  connected = true;
  $('connection').textContent = 'connecté';
  $('connection').className = 'badge on';
  updateButtons();
});

ros.on('close', () => {
  connected = false;
  $('connection').textContent = 'déconnecté';
  $('connection').className = 'badge off';
  updateButtons();
  setTimeout(connect, 2000);  // the topics subscribe again by themselves
});

ros.on('error', () => {});  // followed by 'close'

function topic(name, messageType, options = {}) {
  return new ROSLIB.Topic({ros, name, messageType, ...options});
}

// ---------------------------------------------------------------- state

const state = {
  map: null,           // {width, height, resolution, originX, originY, image: canvas}
  pose: null,          // {x, y, yaw}
  plan: [],            // [{x, y}]
  waypoints: [],       // [{x, y}]
  missionSent: false,  // the list is the mission in progress (status applies to it)
  status: null,        // /waypoints/status
  eStop: false,
};

const view = {scale: 40, cx: 0, cy: 0, fitted: false};  // px per m, center (m)

// ---------------------------------------------------------------- subscriptions

topic('/map', 'nav_msgs/msg/OccupancyGrid', {compression: 'cbor', throttle_rate: 2000, queue_length: 1})
  .subscribe((msg) => {
    const {width, height, resolution, origin} = msg.info;
    const image = document.createElement('canvas');
    image.width = width;
    image.height = height;
    const ctx = image.getContext('2d');
    const pixels = ctx.createImageData(width, height);
    for (let row = 0; row < height; row++) {
      const flipped = (height - 1 - row) * width;  // map row 0 is the bottom (y min)
      for (let col = 0; col < width; col++) {
        const v = msg.data[row * width + col];
        let c;
        if (v < 0) { c = [111, 137, 134, 255]; }                 // unknown
        else if (v >= 65) { c = [20, 20, 20, 255]; }             // occupied
        else { const g = 255 - v * 2; c = [g, g, g, 255]; }      // free
        pixels.data.set(c, (flipped + col) * 4);
      }
    }
    ctx.putImageData(pixels, 0, 0);
    state.map = {width, height, resolution,
                 originX: origin.position.x, originY: origin.position.y, image};
    $('map-empty').hidden = true;
    if (!view.fitted) { fitMap(); view.fitted = true; }
    draw();
  });

topic('/robot_pose', 'geometry_msgs/msg/PoseStamped', {throttle_rate: 200, queue_length: 1})
  .subscribe((msg) => {
    const p = msg.pose.position;
    const yaw = yawOf(msg.pose.orientation);
    state.pose = {x: p.x, y: p.y, yaw};
    $('pose').textContent =
      `x ${p.x.toFixed(2)} m, y ${p.y.toFixed(2)} m, cap ${deg(yaw).toFixed(0)}°`;
    if ($('follow').checked) { view.cx = p.x; view.cy = p.y; }
    draw();
  });

topic('/odometry/filtered', 'nav_msgs/msg/Odometry', {throttle_rate: 250, queue_length: 1})
  .subscribe((msg) => {
    const t = msg.twist.twist;
    $('speed').textContent =
      `${t.linear.x.toFixed(2)} m/s, ${deg(t.angular.z).toFixed(0)} °/s`;
  });

topic('/plan', 'nav_msgs/msg/Path', {throttle_rate: 1000, queue_length: 1})
  .subscribe((msg) => {
    state.plan = msg.poses.map((p) => ({x: p.pose.position.x, y: p.pose.position.y}));
    draw();
  });

topic('/waypoints/status', 'std_msgs/msg/String').subscribe((msg) => {
  state.status = JSON.parse(msg.data);
  showMission();
  draw();
});

topic('/explore/status', 'std_msgs/msg/String').subscribe((msg) => {
  $('explore-status').textContent = {
    exploring: 'en cours', paused: 'en pause', returning: 'retour au départ',
    done: 'terminée', failed: 'échec',
  }[msg.data] || msg.data;
});

topic('/robot_mode', 'std_msgs/msg/String').subscribe((msg) => {
  $('mode').textContent = msg.data;
  $('mode').classList.toggle('alert', msg.data === 'E-STOP' || msg.data === 'NO BOARD');
  lastMode = Date.now();
});
let lastMode = 0;

// Subsystems of robot_status; a status not received for 3 s is shown as unknown (gray)
const HEALTH = [['lidar', 'Lidar'], ['motors', 'Moteurs'], ['imu', 'IMU'], ['camera', 'Caméra']];
const health = {};  // name -> {level, message, at}
// Not throttled: robot_status is one of several publishers of /diagnostics (twist_mux, EKF,
// Nav2, controller_manager: about 5 messages/s), a throttle would drop most of its messages.
topic('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', {queue_length: 10})
  .subscribe((msg) => {
    const now = Date.now();
    for (const st of msg.status) {
      const entry = {level: levelOf(st.level), message: st.message, values: st.values, at: now};
      if (HEALTH.some(([name]) => name === st.name)) {
        health[st.name] = entry;
      } else {
        diagnostics[st.name] = entry;
      }
      if (st.name.startsWith('twist_mux')) showDriving(entry);
    }
    showHealth();
  });

// Every other /diagnostics status, refreshed once a second; gray when silent for 5 s
const diagnostics = {};  // name -> {level, message, values, at}
const diagOpen = new Set();  // statuses whose details are unfolded
const LEVEL_CLASS = ['ok', 'warn', 'error', 'stale'];

function showDiagnostics() {
  const now = Date.now();
  const list = $('diagnostics');
  const names = Object.keys(diagnostics).sort();
  $('diag-empty').hidden = names.length > 0;
  list.innerHTML = '';
  for (const name of names) {
    const d = diagnostics[name];
    const fresh = now - d.at < 5000;
    const li = document.createElement('li');
    li.className = fresh ? LEVEL_CLASS[d.level] || 'stale' : 'stale';
    const details = document.createElement('details');
    details.open = diagOpen.has(name);
    details.ontoggle = () => {
      if (details.open) diagOpen.add(name); else diagOpen.delete(name);
    };
    // "node: status" -> node in gray, status in normal text
    const sep = name.indexOf(': ');
    const summary = document.createElement('summary');
    summary.innerHTML = '<span class="dot"></span>';
    if (sep > 0) {
      const node = document.createElement('span');
      node.className = 'node';
      node.textContent = name.slice(0, sep);
      summary.append(node, name.slice(sep + 2));
    } else {
      summary.append(name);
    }
    const message = document.createElement('div');
    message.className = 'message';
    message.textContent = fresh ? d.message : `pas de nouvelles depuis ${Math.round((now - d.at) / 1000)} s`;
    summary.append(message);
    details.append(summary);
    if (d.values.length) {
      const dl = document.createElement('dl');
      for (const kv of d.values) {
        const dt = document.createElement('dt');
        dt.textContent = kv.key;
        const dd = document.createElement('dd');
        dd.textContent = kv.value.trim();
        dl.append(dt, dd);
      }
      details.append(dl);
    }
    li.append(details);
    list.append(li);
  }
}
setInterval(showDiagnostics, 1000);

// Driving source from twist_mux: the highest-priority velocity topic that is "unmasked"
// (received within its timeout and not overridden), unless a lock holds the robot
const DRIVING_LABELS = {joystick: 'manette', keyboard: 'clavier', navigation: 'navigation'};
let lastDriving = 0;

function showDriving(st) {
  let source = null;
  let best = -1;
  let locked = null;
  for (const {key, value} of st.values) {
    const priority = Number((value.match(/priority #(\d+)/) || [])[1]);
    if (key.startsWith('lock ') && value.trim().startsWith('locked')) {
      locked = key.slice(key.lastIndexOf('.') + 1);
    } else if (key.startsWith('velocity ') && value.trim().startsWith('unmasked') && priority > best) {
      best = priority;
      source = key.slice(key.lastIndexOf('.') + 1);
    }
  }
  $('driving').textContent = locked ? `bloqué (${locked})`
    : source ? DRIVING_LABELS[source] || source : 'aucun';
  $('driving').className = locked ? 'alert' : '';
  lastDriving = Date.now();
}

// DiagnosticStatus.level is a `byte`: a number, or a one-character string, depending on the
// rosbridge version
function levelOf(level) {
  return typeof level === 'number' ? level : String(level).charCodeAt(0) || 0;
}

function showHealth() {
  const now = Date.now();
  const list = $('health');
  list.innerHTML = '';
  for (const [name, label] of HEALTH) {
    const h = health[name];
    const fresh = h && now - h.at < 3000;
    const cls = !fresh ? 'stale' : ['ok', 'warn', 'error'][h.level] || 'stale';
    const li = document.createElement('li');
    li.className = cls;
    li.title = fresh ? h.message : 'pas de nouvelles de robot_status';
    li.innerHTML = '<span class="dot"></span>';
    li.append(label);
    const detail = document.createElement('span');
    detail.className = 'detail';
    detail.textContent = !fresh ? '–' : h.level >= 2 ? 'absent' : h.message;
    li.append(detail);
    list.appendChild(li);
  }
  if (now - lastDriving > 5000) {
    $('driving').textContent = '–';
    $('driving').className = '';
  }
  if (now - lastMode > 3000) {
    $('mode').textContent = '–';
    $('mode').classList.remove('alert');
  }
}
setInterval(showHealth, 1000);

const eStopTopic = topic('/e_stop', 'std_msgs/msg/Bool');
eStopTopic.subscribe((msg) => { state.eStop = msg.data; updateButtons(); });

const goalTopic = topic('/waypoints/goal', 'nav_msgs/msg/Path');
const cancelTopic = topic('/waypoints/cancel', 'std_msgs/msg/Empty');
const resumeTopic = topic('/explore/resume', 'std_msgs/msg/Bool');
const resetService = new ROSLIB.Service({
  ros, name: '/slam_toolbox/reset', serviceType: 'slam_toolbox/srv/Reset'});

// ---------------------------------------------------------------- actions

$('estop').onclick = () => {
  state.eStop = !state.eStop;  // also echoed by the subscription
  eStopTopic.publish({data: state.eStop});
  updateButtons();
};

$('explore-pause').onclick = () => resumeTopic.publish({data: false});
$('explore-resume').onclick = () => resumeTopic.publish({data: true});

$('wp-send').onclick = () => {
  const n = state.waypoints.length;
  const poses = state.waypoints.map((w, i) => {
    // Heading: towards the next waypoint; the last one keeps the direction of arrival
    const from = i < n - 1 ? w : (state.waypoints[i - 1] || state.pose || w);
    const to = i < n - 1 ? state.waypoints[i + 1] : w;
    const yaw = Math.atan2(to.y - from.y, to.x - from.x) || 0;
    return {
      header: {frame_id: 'map'},
      pose: {position: {x: w.x, y: w.y, z: 0},
             orientation: {x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2)}},
    };
  });
  goalTopic.publish({header: {frame_id: 'map'}, poses});
  state.missionSent = true;
  state.status = null;
  showMission();
};

$('wp-cancel').onclick = () => cancelTopic.publish({});

// New empty map: slam_toolbox forgets its pose graph and starts again from the next scan.
// The waypoints and the mission refer to the old map: cleared, mission stopped.
$('map-reset').onclick = () => {
  if (!confirm('Effacer la carte ? slam_toolbox repart d\'une carte vierge.')) { return; }
  cancelTopic.publish({});
  $('map-reset').disabled = true;
  resetService.callService({pause_new_measurements: false}, () => {
    state.map = null;
    state.plan = [];
    state.waypoints = [];
    view.fitted = false;  // fit the new map when it comes
    $('map-empty').hidden = false;
    edited();
  }, (error) => {
    alert(`Échec de l'effacement de la carte : ${error}`);
    updateButtons();
  });
};

$('wp-undo').onclick = () => { state.waypoints.pop(); edited(); };
$('wp-clear').onclick = () => { state.waypoints = []; edited(); };

function edited() {
  state.missionSent = false;  // the list no longer matches the mission in progress
  showMission();
  draw();
}

function updateButtons() {
  const running = state.status && state.status.state === 'running';
  $('estop').disabled = !connected;
  $('estop').textContent = state.eStop ? 'LIBÉRER' : 'ARRÊT';
  $('estop').classList.toggle('locked', state.eStop);
  $('wp-send').disabled = !connected || state.waypoints.length === 0;
  $('wp-cancel').disabled = !connected || !running;
  $('explore-pause').disabled = !connected;
  $('explore-resume').disabled = !connected;
  $('map-reset').disabled = !connected;
}

const MISSION_STATES = {
  idle: 'aucune', running: 'en cours', succeeded: 'terminée',
  failed: 'échec', canceled: 'annulée',
};

function showMission() {
  const s = state.status;
  const list = $('waypoints');
  list.innerHTML = '';
  state.waypoints.forEach((w, i) => {
    const li = document.createElement('li');
    li.textContent = `${w.x.toFixed(2)}, ${w.y.toFixed(2)}`;
    li.className = waypointClass(i);
    list.appendChild(li);
  });
  if (s && s.total) {
    let text = `Mission : ${MISSION_STATES[s.state] || s.state}`;
    if (s.state === 'running') { text += `, point ${s.current + 1} / ${s.total}`; }
    if (s.missed.length) { text += `, ${s.missed.length} manqué(s)`; }
    $('mission').textContent = text;
  } else {
    $('mission').textContent = state.waypoints.length ?
      'Points à envoyer' : 'Cliquer sur la carte pour placer des points';
  }
  updateButtons();
}

function waypointClass(i) {
  const s = state.status;
  if (!state.missionSent || !s || !s.total) { return ''; }
  if (s.missed.includes(i)) { return 'missed'; }
  if (s.state === 'succeeded' || i < s.current) { return 'done'; }
  if (s.state === 'running' && i === s.current) { return 'current'; }
  return '';
}

// ---------------------------------------------------------------- map view

const canvas = $('map');
const ctx = canvas.getContext('2d');

function resize() {
  const ratio = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * ratio;
  canvas.height = canvas.clientHeight * ratio;
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  draw();
}
window.addEventListener('resize', resize);

function toScreen(x, y) {
  return [canvas.clientWidth / 2 + (x - view.cx) * view.scale,
          canvas.clientHeight / 2 - (y - view.cy) * view.scale];
}

function toWorld(sx, sy) {
  return [view.cx + (sx - canvas.clientWidth / 2) / view.scale,
          view.cy - (sy - canvas.clientHeight / 2) / view.scale];
}

function fitMap() {
  const m = state.map;
  if (!m) { return; }
  const w = m.width * m.resolution;
  const h = m.height * m.resolution;
  view.cx = m.originX + w / 2;
  view.cy = m.originY + h / 2;
  view.scale = Math.min(canvas.clientWidth / w, canvas.clientHeight / h) * 0.95;
}

let drawPending = false;
function draw() {
  if (drawPending) { return; }
  drawPending = true;
  requestAnimationFrame(() => { drawPending = false; render(); });
}

function render() {
  ctx.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
  const m = state.map;
  if (m) {
    const [x0, y0] = toScreen(m.originX, m.originY + m.height * m.resolution);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(m.image, x0, y0, m.width * m.resolution * view.scale,
                  m.height * m.resolution * view.scale);
  }
  drawGrid();

  if (state.plan.length > 1) {
    ctx.strokeStyle = '#e53935';
    ctx.lineWidth = 2;
    polyline(state.plan);
  }

  if (state.waypoints.length) {
    ctx.strokeStyle = 'rgba(66, 165, 245, 0.8)';
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 2;
    polyline(state.waypoints);
    ctx.setLineDash([]);
    state.waypoints.forEach((w, i) => {
      const [sx, sy] = toScreen(w.x, w.y);
      const c = waypointClass(i);
      ctx.fillStyle = {current: '#ffb74d', done: '#66bb6a', missed: '#e57373'}[c] || '#42a5f5';
      ctx.beginPath();
      ctx.arc(sx, sy, 10, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillStyle = '#000';
      ctx.font = 'bold 12px system-ui';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(i + 1), sx, sy);
    });
  }

  if (state.pose) {
    const [sx, sy] = toScreen(state.pose.x, state.pose.y);
    const r = Math.max(8, 0.2 * view.scale);  // robot about 30 x 33 cm
    ctx.save();
    ctx.translate(sx, sy);
    ctx.rotate(-state.pose.yaw);
    ctx.fillStyle = '#00e676';
    ctx.strokeStyle = '#003d1f';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(r, 0);
    ctx.lineTo(-r * 0.7, r * 0.6);
    ctx.lineTo(-r * 0.4, 0);
    ctx.lineTo(-r * 0.7, -r * 0.6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
}

function polyline(points) {
  ctx.beginPath();
  points.forEach((p, i) => {
    const [sx, sy] = toScreen(p.x, p.y);
    if (i === 0) { ctx.moveTo(sx, sy); } else { ctx.lineTo(sx, sy); }
  });
  ctx.stroke();
}

function drawGrid() {
  // 1 m grid, and the axes of the map frame at its origin
  const [wx0, wy1] = toWorld(0, 0);
  const [wx1, wy0] = toWorld(canvas.clientWidth, canvas.clientHeight);
  if (view.scale < 8) { return; }
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = Math.ceil(wx0); x <= wx1; x++) {
    const [sx] = toScreen(x, 0);
    ctx.moveTo(sx, 0); ctx.lineTo(sx, canvas.clientHeight);
  }
  for (let y = Math.ceil(wy0); y <= wy1; y++) {
    const [, sy] = toScreen(0, y);
    ctx.moveTo(0, sy); ctx.lineTo(canvas.clientWidth, sy);
  }
  ctx.stroke();
  const [ox, oy] = toScreen(0, 0);
  ctx.lineWidth = 2;
  ctx.strokeStyle = '#ef5350';
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox + 0.5 * view.scale, oy); ctx.stroke();
  ctx.strokeStyle = '#66bb6a';
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox, oy - 0.5 * view.scale); ctx.stroke();
}

// Mouse / touch: drag to pan, click to add a waypoint, wheel to zoom
let drag = null;
canvas.addEventListener('pointerdown', (e) => {
  drag = {x: e.offsetX, y: e.offsetY, cx: view.cx, cy: view.cy, moved: false};
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener('pointermove', (e) => {
  if (!drag) { return; }
  const dx = e.offsetX - drag.x;
  const dy = e.offsetY - drag.y;
  if (Math.hypot(dx, dy) > 5) {
    drag.moved = true;
    $('follow').checked = false;
  }
  if (drag.moved) {
    view.cx = drag.cx - dx / view.scale;
    view.cy = drag.cy + dy / view.scale;
    draw();
  }
});
canvas.addEventListener('pointerup', (e) => {
  if (drag && !drag.moved) {
    const [x, y] = toWorld(e.offsetX, e.offsetY);
    state.waypoints.push({x, y});
    edited();
  }
  drag = null;
});
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  zoomAt(e.deltaY < 0 ? 1.2 : 1 / 1.2, e.offsetX, e.offsetY);
}, {passive: false});

function zoomAt(factor, sx, sy) {
  const [wx, wy] = toWorld(sx, sy);
  view.scale = Math.min(400, Math.max(2, view.scale * factor));
  const [nx, ny] = toWorld(sx, sy);  // keep the point under the cursor in place
  view.cx += wx - nx;
  view.cy += wy - ny;
  draw();
}

$('zoom-in').onclick = () => zoomAt(1.4, canvas.clientWidth / 2, canvas.clientHeight / 2);
$('zoom-out').onclick = () => zoomAt(1 / 1.4, canvas.clientWidth / 2, canvas.clientHeight / 2);
$('fit').onclick = () => { $('follow').checked = false; fitMap(); draw(); };

// ---------------------------------------------------------------- helpers

function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

function deg(rad) { return rad * 180 / Math.PI; }

// ---------------------------------------------------------------- video

const video = $('video');
// No stream (camera or web_video_server stopped): message, and a new try every 5 s
video.onerror = () => {
  $('video-error').hidden = false;
  setTimeout(() => { video.src = VIDEO_URL + '&t=' + Date.now(); }, 5000);
};
video.onload = () => { $('video-error').hidden = true; };
video.src = VIDEO_URL;

// ---------------------------------------------------------------- start

resize();
showMission();
connect();
