// Mission Control page: status bar, three.js view of the MuJoCo twin, CSCI-513 tests, driving, panels.
// The server (server.py) does all physics and runs the tests; this only draws what it sends.
'use strict';
const $ = (id) => document.getElementById(id);
const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v)) ? '–' : Number(v).toFixed(d);
const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const hfmt = (h) => Math.abs(h) < 0.005 ? '0.00' : fmt(h);       // barrier value h (m), no '-0.00'
const kv = (rows) => rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join('');
let ws, status = null, lastPose = null, view = 'chase', limits = null;
// ?projector: only the 3D view, from above, framed on the floor picture (laptop viewer -> floor projector)
const PROJECTOR = new URLSearchParams(location.search).has('projector');
let noTwin = false;              // robot without MuJoCo: plain floor grid, camera follows the SLAM pose

const CAR_COLORS = ['#34d399', '#60a5fa', '#f59e0b', '#c084fc', '#f472b6', '#22d3ee', '#facc15', '#fb7185'];
const LOCK = {
  NONE: ['#64748b', 'idle'], IDLE: ['#64748b', 'idle'], WAITING_ACKS: ['#f5a524', 'waiting'],
  GRANTED: ['#22c55e', 'granted'], INSIDE: ['#3b82f6', 'in box'], RELEASED: ['#94a3b8', 'released'],
};
const carName = (id) => id === 0 ? 'robot' : `ghost ${id}`;
const lockPill = (s) => { const [c, t] = LOCK[s] || LOCK.NONE; return `<span class="lk" style="background:${c}22;color:${c};border:1px solid ${c}88">${t}</span>`; };

// ------------------------------------------------------------------ websocket
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onmessage = (e) => {
    let m;
    try {
      m = JSON.parse(e.data);
      if (m.t === 'status') onStatus(m);
      else if (m.t === 'pose') onPose(m);
      else if (m.t === 'scan') onScan(m);
      else if (m.t === 'pong') onPong(m);
      else if (m.t === 'svc_log') showSvcLog(m);
      else if (m.t === 'test_result' && m.result) onResult(m.result);
    } catch (err) { pageError(m && m.t, err); }      // one bad message never stops the page
  };
  ws.onopen = () => send({ t: 'test_result' });
  ws.onclose = () => { $('rtt').textContent = 'offline'; setTimeout(connect, 1000); };
}
let errCount = 0;
function pageError(where, err) {
  errCount += 1;
  console.error(where, err);
  $('pageErr').textContent = `page: ${errCount} display error(s), last in ${where || 'render'}: ${err && err.message ? err.message : err} (the robot is not affected)`;
  $('pageErr').classList.remove('hide');
}
const send = (m) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify(m)); };
const pings = {};
let pingId = 0;
setInterval(() => { pings[++pingId] = performance.now(); send({ t: 'ping', id: pingId }); }, 1000);
function onPong(m) { const t0 = pings[m.id]; delete pings[m.id]; if (t0) $('rtt').textContent = `${Math.round(performance.now() - t0)} ms`; }

// ------------------------------------------------------------------ status bar + panels
function onStatus(s) {
  status = s; limits = s.limits;
  $('name').textContent = s.name + (s.fake ? ' · fake robot' : '');
  document.title = `${s.name} · Mission Control`;
  $('mode').textContent = s.mode.toUpperCase();
  $('mode').className = 'pill ' + (s.mode === 'drive' ? 'amber' : s.mode === 'mirror' ? 'blue' : '');
  $('armed').classList.toggle('hide', !s.armed);
  $('estopBadge').classList.toggle('hide', !s.estop);
  $('estopReset').classList.toggle('hide', !s.estop);
  $('domain').textContent = `ROS ${s.domain}`;
  $('dots').innerHTML = s.sensors.map((x) => `<i class="dot ${x.dot}" title="${esc(x.name)} · ${esc(x.topic)}\n` +
    (x.hz === null ? (x.dot === 'green' ? 'OK' : x.dot === 'grey' ? 'not checked' : 'failed') :
      `${x.hz} Hz (expected ${x.expected}) · last ${x.age === null ? 'never' : x.age + ' s ago'}`) + `"></i>`).join('');
  const bars = s.jetson.wifi_bars || 0;
  document.querySelectorAll('#wifi .bars b').forEach((b, i) => b.classList.toggle('on', i < bars));
  $('wifi').title = s.jetson.wifi_dbm === null ? 'Wi-Fi: no RSSI here' : `Wi-Fi ${s.jetson.wifi_dbm} dBm`;
  const j = s.jetson;
  $('jetTxt').textContent = `CPU ${fmt(j.cpu_pct, 0)}% · GPU ${fmt(j.gpu_pct, 0)}% · ${j.ram_used_mb ? (j.ram_used_mb / 1024).toFixed(1) : '–'}G · ${fmt(j.temp_c, 0)}°C`;
  $('jet').title = `Jetson · power mode ${j.power_mode || 'unknown'}`;
  const b = s.battery;
  $('battPct').textContent = b.percent === null ? '–' : `${b.percent}%`;
  $('battFill').style.width = `${b.percent || 0}%`;
  $('battLeft').textContent = b.minutes_left === null ? '' : `~${b.minutes_left}m`;
  $('bat').className = 'grp ' + b.level;
  $('bat').title = `${b.volts} V resting (now ${b.volts_now} V)` + (b.pct_per_min !== null ? ` · ${b.pct_per_min} %/min` : '');
  const banner = s.estop ? ['E-STOP latched: the robot is held at zero velocity', 'red'] :
    b.level === 'critical' ? [`Battery critical (${b.volts} V): stop and charge now`, 'red'] :
    b.level === 'low' ? [`Battery low (${b.volts} V): charge soon`, ''] :
    s.disk.warn ? [`Log disk ${s.disk.percent}% full (${s.disk.free_gb} GB free)`, ''] : null;
  $('banner').classList.toggle('hide', !banner);
  if (banner) { $('banner').textContent = banner[0]; $('banner').className = banner[1]; }
  // drive tab
  document.querySelectorAll('#modes button').forEach((x) => x.classList.toggle('on', x.dataset.mode === s.mode));
  $('modeHint').textContent = {
    sim: 'Sim only: keys move the twin; the real robot is never commanded.',
    mirror: 'Mirror: the twin follows the real robot. Drive it with the Xbox pad or anything else.',
    drive: 'Drive: keys move the twin, and the real robot too once armed. Robot tests need this.' }[s.mode];
  $('arm').checked = s.armed; $('arm').disabled = s.mode !== 'drive' || s.estop;
  $('driveKv').innerHTML = kv([['zeroed because', s.drive_reason || '–'], ['anchored', s.anchored ? 'yes' : 'no · Place robot'],
    ['twin vs real', s.divergence === null ? '–' : `${fmt(s.divergence)} m`],
    ['twin touches', s.collisions.length ? s.collisions.slice(0, 3).join(', ') : 'nothing']]);
  $('pubs').textContent = `Publishing to the motors: ${s.cmd_publishers.length ? s.cmd_publishers.join(', ') : 'nobody'}`;
  renderServices(s.services);
  $('batKv').innerHTML = kv([['voltage', `${fmt(b.volts)} V resting · ${fmt(b.volts_now)} V now`],
    ['charge', b.percent === null ? '–' : `${b.percent}%`], ['time left', b.minutes_left === null ? 'measuring…' : `~${b.minutes_left} min`],
    ['drain', b.pct_per_min === null ? '–' : `${b.pct_per_min} %/min`]]);
  $('sensKv').innerHTML = kv(s.sensors.map((x) => [x.name, x.hz === null ? x.dot : `${x.hz} / ${x.expected} Hz · ${x.age === null ? 'never' : x.age + ' s'}`]));
  $('logDir').textContent = `Session logs: ${s.log_dir}`;
  $('events').innerHTML = s.events.slice().reverse().map((e) =>
    `<div class="ev ${e.severity}"><span class="s">${e.time}</span><span class="src">${esc(e.source)}</span><span>${esc(e.why)}</span></div>`).join('');
  if (s.twin_error) {                 // no campus here: a small note in the corner, never over the robot
    $('twinMsg').textContent = `No campus twin here: ${s.twin_error}. Grid = SLAM map, 1 square = 0.5 m.`;
    $('twinMsg').classList.add('corner'); $('twinMsg').classList.remove('hide');
  }
  renderTests(s.tests);
}

let svcSig = '';
function renderServices(list) {
  const sig = JSON.stringify(list.map((s) => [s.name, s.state]));
  if (sig === svcSig) return; svcSig = sig;
  $('svcList').innerHTML = list.map((s) => {
    const running = s.state.startsWith('running');
    return `<div class="svc"><div class="top"><b>${esc(s.title)}</b>
      <span class="state ${running ? 'running' : s.state.startsWith('exited') ? 'exited' : ''}">${esc(s.state)}</span></div>
      <code>+ cd ${esc(s.cwd)} && ${esc(s.cmd)}</code>
      <button data-svc="${s.name}" data-do="${running ? 'stop' : 'start'}" ${s.state === 'robot only' || s.state.includes('elsewhere') ? 'disabled' : ''}>${running ? 'Stop' : 'Start'}</button>
      <button data-log="${s.name}">Log</button></div>`;
  }).join('');
}
$('svcList').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.dataset.svc) send({ t: 'svc', name: b.dataset.svc, do: b.dataset.do });
  if (b.dataset.log) send({ t: 'svc_log', name: b.dataset.log });
});
function showSvcLog(m) { $('svcLog').classList.remove('hide'); $('svcLog').textContent = `${m.name}\n` + m.log.join('\n'); }
document.querySelectorAll('#tabs button').forEach((b) => b.onclick = () => {
  document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('on', x === b));
  document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('on', t.id === 'tab-' + b.dataset.tab));
});
document.querySelectorAll('#modes button').forEach((b) => b.onclick = () => send({ t: 'mode', mode: b.dataset.mode }));
$('arm').onchange = (e) => send({ t: 'arm', on: e.target.checked });
$('estop').onclick = () => send({ t: 'estop' });
$('estopReset').onclick = () => send({ t: 'estop_reset' });
$('homeBtn').onclick = () => send({ t: 'home' });

// ------------------------------------------------------------------ tests tab
let tSource = 'twin', optsFilled = false, geoSig = '', lastTests = null;
document.querySelectorAll('#tSource button').forEach((b) => b.onclick = () => {
  tSource = b.dataset.src;
  document.querySelectorAll('#tSource button').forEach((x) => x.classList.toggle('on', x === b));
  renderTests(lastTests);
});
$('tCheck').onclick = () => send({ t: 'test_check', scenario: $('tScen').value, variant: $('tVar').value, source: tSource,
  place: tSource === 'twin' && $('tPlace').value !== 'here' ? $('tPlace').value : null });
$('tStart').onclick = () => { stopReplay(); send({ t: 'test_start', scenario: $('tScen').value, variant: $('tVar').value, source: tSource }); };
$('tStop').onclick = () => send({ t: 'test_stop' });
$('tRotate').onclick = () => send({ t: 'test_rotate', deg: +$('tRotate').dataset.deg });
$('tFind').onclick = () => send({ t: 'test_find', scenario: $('tScen').value, variant: $('tVar').value });

function renderTests(T) {
  if (!T) return;
  lastTests = T;
  if (!optsFilled) {
    $('tScen').innerHTML = T.scenarios.map((s) => `<option>${esc(s)}</option>`).join('');
    $('tPlace').innerHTML = (T.sites || []).map((s) => `<option>${esc(s)}</option>`).join('') +
      '<option value="here">Where the twin robot is now</option>';
    $('tVar').innerHTML = T.variants.map((v) => `<option value="${v}">${v === 'full' ? 'full (lock + CBF + margin)' : v + ' (ablation)'}</option>`).join('');
    optsFilled = true;
  }
  $('tSourceHint').textContent = tSource === 'twin'
    ? (noTwin ? 'Simulation only (team fastsim + coord_core, no campus here); nothing physical moves.'
              : 'The robot is simulated in the campus twin; nothing physical moves.')
    : 'The real robot drives its lane while ghost cars are simulated. Needs Drive mode + Arm.';
  $('tPlaceWrap').classList.toggle('hide', tSource !== 'twin');
  const running = T.state === 'running', p = T.prep;
  const ready = T.state === 'ready' && p && p.source === tSource;
  $('tStart').disabled = running || (T.check_required !== false && !ready);   // no Check space needed when not required
  $('tStop').disabled = !running;
  $('tCheck').disabled = running || T.state === 'searching';
  $('tState').textContent = T.error ? T.error : running ? 'Running…' : T.reason || '';
  // pre-flight
  if (p) {
    $('tPre').innerHTML = p.preflight.map((i) => {
      const cls = i.ok ? 'ok' : i.name.startsWith('Drive mode') ? 'wait' : 'bad';
      return `<li class="${cls}"><span class="ic">${i.ok ? '✓' : cls === 'wait' ? '!' : '✕'}</span>${esc(i.name)}<span class="why">${esc(i.why || '')}</span></li>`;
    }).join('');
    $('tSpace').innerHTML = p.clear
      ? `<div class="big ok">✓ Lane clear</div><div class="hint">${esc(p.geometry.name)}: ${p.source === 'twin' ? (noTwin ? 'no campus here, nothing to collide with' : 'every lane checked against the campus (buildings, trunks, signs)') : "the robot's lane checked with the lidar"}, ${fmt(p.geometry.zone_half_width)} m each side.</div>`
      : `<div class="big bad">✕ Blocked</div><div class="hint">${p.blocked_n} points inside the robot's lane (red in the twin).` +
        (p.rotate_deg !== null ? ` Turning ${p.rotate_deg > 0 ? 'left' : 'right'} ${Math.abs(p.rotate_deg)}° fits.` : p.source === 'twin' ? ' No heading fits here.' : ' No heading fits here: move the robot.') + '</div>';
    const canRot = !p.clear && p.rotate_deg !== null && p.source === 'twin';
    $('tFind').classList.toggle('hide', p.clear || p.source !== 'twin');
    $('tRotate').classList.toggle('hide', !canRot);
    if (canRot) { $('tRotate').dataset.deg = p.rotate_deg; $('tRotate').textContent = `↻ Turn the twin ${p.rotate_deg > 0 ? '+' : ''}${p.rotate_deg}° and check again`; }
    if (p.source === 'robot' && !p.clear && p.rotate_deg !== null)
      $('tSpace').innerHTML += `<div class="hint">Turn the robot ${p.rotate_deg > 0 ? 'left' : 'right'} by ${Math.abs(p.rotate_deg)}° (Drive tab) and check again.</div>`;
    const sig = JSON.stringify([p.geometry.name, p.geometry.zone[0], p.clear, p.blocked_n]);
    if (sig !== geoSig) { geoSig = sig; drawScenario(p.geometry, p.clear); }
  }
  $('tLiveCard').classList.toggle('hide', !running && !replay.frames);
  const chip = $('testChip');
  chip.classList.toggle('hide', !running);
  if (running) { chip.className = 'pill green'; chip.textContent = `● TEST ${p ? p.scenario : ''}`; }
}

function renderLive(test, geo) {
  const pct = 100 * test.t / test.duration;
  $('tProg').style.width = `${Math.min(100, pct)}%`;
  $('tTime').textContent = `t = ${fmt(test.t, 1)} s of ${fmt(test.duration, 0)} s` + (test.paused ? ` · PAUSED: ${test.paused}` : '');
  $('tCars').innerHTML = '<tr><th>car</th><th>lock</th><th>v m/s</th><th>min h</th><th>cbf</th></tr>' +
    test.cars.map((c) => `<tr><td><span class="sw" style="background:${CAR_COLORS[c.id % 8]}"></span>${carName(c.id)}${c.finished ? ' ✓' : ''}</td>
      <td>${lockPill(c.lock)}${c.fail_safe ? ' <span class="lk" style="color:#ef4444;border:1px solid #ef4444">FS</span>' : ''}</td>
      <td>${fmt(c.v)}</td><td>${c.finished || c.min_h === null || c.min_h > 1e3 ? '–' : hfmt(c.min_h)}</td><td>${esc(String(c.cbf).replace('CbfStatus.', '').toLowerCase())}</td></tr>`).join('');
  $('tLegend').innerHTML = Object.entries({ WAITING_ACKS: 0, GRANTED: 0, INSIDE: 0 }).map(([k]) =>
    `<span><i style="background:${LOCK[k][0]}"></i>${LOCK[k][1]}</span>`).join('') + '<span>ring = lock state</span>';
  const holder = test.cars.find((c) => c.lock === 'GRANTED' || c.lock === 'INSIDE');
  const minh = Math.min(...test.cars.filter((c) => !c.finished && c.min_h !== null && c.min_h < 1e3).map((c) => c.min_h));
  $('scenHud').classList.remove('hide');
  $('scenHud').innerHTML = `<div class="t">${esc(geo ? geo.name : 'test')}</div>
    <div class="bar"><b style="width:${Math.min(100, pct)}%"></b></div>
    <div class="row"><span class="muted">time</span><span class="num">${fmt(test.t, 1)} / ${fmt(test.duration, 0)} s</span></div>
    <div class="row"><span class="muted">lock holder</span><span>${holder ? carName(holder.id) : '–'}</span></div>
    <div class="row"><span class="muted">min h (CBF)</span><span class="num" style="color:${minh < -0.01 ? '#ef4444' : '#86efac'}">${Number.isFinite(minh) ? hfmt(minh) : '–'}</span></div>
    <div class="row"><span class="muted">cars</span><span>${test.cars.map((c) => `<i class="sw" style="background:${CAR_COLORS[c.id % 8]}"></i>`).join('')}</span></div>`;
}

let result = null;
function onResult(r) {
  result = r;
  $('tResCard').classList.remove('hide');
  $('tab-tests').prepend($('tResCard'));
  $('panel').scrollTop = 0;
  $('tVerdict').className = 'verdict ' + (r.pass ? 'pass' : 'fail');
  $('tVerdict').innerHTML = `${r.pass ? 'PASS' : 'FAIL'}<small>${esc(r.scenario)} · ${esc(r.variant)} · ${r.source === 'robot' ? 'real robot' : 'twin simulation'}${r.aborted ? ' · aborted: ' + esc(r.aborted) : ''}</small>`;
  $('tChecks').innerHTML = r.checks.map((c) => `<li class="${c.ok ? 'ok' : 'bad'}"><span class="ic">${c.ok ? '✓' : '✕'}</span>${esc(c.name)}</li>`).join('');
  const m = r.metrics;
  $('tMetrics').innerHTML = [['min h (closest approach margin)', m.min_h === null || m.min_h === undefined ? '–' : hfmt(m.min_h) + ' m'], ['time to clear', m.time_to_clear === null || m.time_to_clear === undefined ? '–' : fmt(m.time_to_clear, 1) + ' s'],
    ['max wait', m.max_wait === undefined || m.max_wait === null ? '–' : fmt(m.max_wait, 1) + ' s'],
    ['order', (r.order || []).map(carName).join(' → ') || '–']].map(([k, v]) => `<div><b>${esc(v)}</b><span>${esc(k)}</span></div>`).join('');
  $('tFolder').textContent = r.folder ? `Saved: ${r.folder}` : '';
  replay.frames = r.frames || null; replay.C = r.C; replay.geo = r.geometry;
  $('tSlider').max = replay.frames ? replay.frames.length - 1 : 0;
  $('tSlider').value = $('tSlider').max;
  if (replay.frames && replay.frames.length) $('tReplayT').textContent = `${fmt(replay.frames[replay.frames.length - 1][0], 1)} s`;
}

// replay of a finished run (scenario frame -> campus with the run's placement C)
const replay = { frames: null, C: null, i: 0, playing: false, timer: null };
function stopReplay() { replay.playing = false; clearInterval(replay.timer); $('tPlay').textContent = '▶ Replay'; showRobot(true); }
$('tPlay').onclick = () => {
  if (!replay.frames) return;
  if (replay.playing) { stopReplay(); return; }
  replay.playing = true; $('tPlay').textContent = '❚❚ Pause';
  if (+$('tSlider').value >= replay.frames.length - 1) $('tSlider').value = 0;
  replay.timer = setInterval(() => {
    const i = +$('tSlider').value + 1;
    if (i >= replay.frames.length) { stopReplay(); return; }
    $('tSlider').value = i; showFrame(i);
  }, 200);
};
$('tSlider').oninput = () => showFrame(+$('tSlider').value);
function compose(C, x, y, yaw) { const c = Math.cos(C[2]), s = Math.sin(C[2]); return [C[0] + c * x - s * y, C[1] + s * x + c * y, C[2] + yaw]; }
function showFrame(i) {
  const f = replay.frames && replay.frames[i]; if (!f) return;
  $('tReplayT').textContent = `${fmt(f[0], 1)} s`;
  showRobot(false);
  const cars = f[1].map((c, k) => { const p = compose(replay.C, c[0], c[1], c[2]); return { id: k, x: p[0], y: p[1], yaw: p[2], lock: c[3] }; });
  drawCars(cars, true);
}

// ------------------------------------------------------------------ driving (dead-man)
const held = new Set();
const KEYMAP = { w: 'w', arrowup: 'w', s: 's', arrowdown: 's', a: 'a', arrowleft: 'a', d: 'd', arrowright: 'd', q: 'q', e: 'e' };
let slow = false, wasDriving = false;
function driveVector() {
  if (!limits) return [0, 0, 0];
  const v = (k) => held.has(k) ? 1 : 0;
  return [(v('w') - v('s')) * limits.max_linear, (v('q') - v('e')) * limits.max_lateral, (v('a') - v('d')) * limits.max_angular];
}
setInterval(() => {
  const [vx, vy, wz] = driveVector();
  const driving = vx || vy || wz;
  if (driving || wasDriving) send({ t: 'keys', vx, vy, wz, slow });
  wasDriving = !!driving;
}, 100);
const typing = (e) => ['INPUT', 'TEXTAREA', 'SELECT'].includes(e.target.tagName) && e.target.type !== 'checkbox' && e.target.type !== 'range';
addEventListener('keydown', (e) => {
  if (typing(e)) return;
  const k = e.key.toLowerCase();
  if (k === ' ') { e.preventDefault(); send({ t: 'estop' }); return; }
  if (k === 'shift') slow = true;
  if (KEYMAP[k]) { e.preventDefault(); held.add(KEYMAP[k]); }
  if ('1234'.includes(k) && k.length === 1) setView(['top', 'chase', 'fp', 'orbit'][+k - 1]);
});
addEventListener('keyup', (e) => { const k = e.key.toLowerCase(); if (k === 'shift') slow = false; if (KEYMAP[k]) held.delete(KEYMAP[k]); });
addEventListener('blur', () => held.clear());
document.addEventListener('visibilitychange', () => { if (document.hidden) held.clear(); });
document.querySelectorAll('#pad button').forEach((b) => {
  const on = (e) => { e.preventDefault(); held.add(b.dataset.k); b.classList.add('held'); };
  const off = () => { held.delete(b.dataset.k); b.classList.remove('held'); };
  b.addEventListener('pointerdown', on); b.addEventListener('pointerup', off);
  b.addEventListener('pointerleave', off); b.addEventListener('pointercancel', off);
});

// ------------------------------------------------------------------ three.js twin
const canvas = $('c');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xc9d8e6);
scene.fog = new THREE.Fog(0xc9d8e6, 40, 140);
const camera = new THREE.PerspectiveCamera(60, 1, 0.02, 3000);
camera.up.set(0, 0, 1);
const controls = new THREE.OrbitControls(camera, canvas);
controls.enabled = false;
scene.add(new THREE.HemisphereLight(0xffffff, 0x50604a, 0.8));
const sun = new THREE.DirectionalLight(0xffffff, 0.65); sun.position.set(30, -40, 80); scene.add(sun);

const bodies = [];              // Object3D per moving MuJoCo body (the robot's links)
let sceneInfo = null;
const realMarker = new THREE.Group();
{
  const box = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.26, 0.02), new THREE.MeshBasicMaterial({ color: 0xff8800, transparent: true, opacity: 0.45 }));
  box.position.z = 0.01;
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.05, 0.12, 12), new THREE.MeshBasicMaterial({ color: 0xff8800 }));
  nose.rotation.z = -Math.PI / 2; nose.position.set(0.2, 0, 0.02);
  realMarker.add(box, nose); realMarker.visible = false; scene.add(realMarker);
}
const scanGeom = new THREE.BufferGeometry();
scanGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * 1000), 3));
const scanPts = new THREE.Points(scanGeom, new THREE.PointsMaterial({ color: 0xff2050, size: 0.05 }));
scene.add(scanPts);

function quat(q) { return new THREE.Quaternion(q[1], q[2], q[3], q[0]); }   // MuJoCo w,x,y,z -> three x,y,z,w
function material(c) { return new THREE.MeshLambertMaterial({ color: new THREE.Color(c[0], c[1], c[2]), transparent: c[3] < 0.99, opacity: c[3] }); }
const UNIT = {
  box: () => new THREE.BoxGeometry(2, 2, 2), sphere: () => new THREE.SphereGeometry(1, 10, 8),
  ellipsoid: () => new THREE.SphereGeometry(1, 8, 6),
  cylinder: () => new THREE.CylinderGeometry(1, 1, 2, 10).rotateX(Math.PI / 2),
  capsule: () => new THREE.CylinderGeometry(1, 1, 2, 10).rotateX(Math.PI / 2),
};
function scaleOf(g) {
  const s = g.s;
  if (g.t === 'box' || g.t === 'ellipsoid') return new THREE.Vector3(s[0], s[1], s[2]);
  if (g.t === 'sphere') return new THREE.Vector3(s[0], s[0], s[0]);
  return new THREE.Vector3(s[0], s[0], s[1]);
}

async function loadScene() {
  const [info, bin] = await Promise.all([fetch('/scene.json').then((r) => r.ok ? r.json() : Promise.reject(r.statusText)),
    fetch('/scene.bin').then((r) => r.arrayBuffer())]);
  sceneInfo = info;
  for (let i = 0; i < info.bodies; i++) { const o = new THREE.Group(); bodies.push(o); scene.add(o); }
  const meshCache = {};
  const geomOf = (m) => {
    if (!meshCache[m.v[0]]) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bin, m.v[0], m.v[1] * 3), 3));
      g.setIndex(new THREE.BufferAttribute(new Uint32Array(bin, m.f[0], m.f[1] * 3), 1));
      g.computeVertexNormals();
      meshCache[m.v[0]] = g;
    }
    return meshCache[m.v[0]];
  };
  const inst = {}, m4 = new THREE.Matrix4();
  for (const g of info.geoms) {
    if (g.b === undefined && UNIT[g.t]) { (inst[g.t] = inst[g.t] || []).push(g); continue; }
    let obj;
    if (g.t === 'mesh') obj = new THREE.Mesh(geomOf(g.m), material(g.c));
    else if (g.t === 'plane') {
      const size = g.s[0] > 0 ? 2 * g.s[0] : 4 * info.extent;
      obj = new THREE.Mesh(new THREE.PlaneGeometry(size, g.s[1] > 0 ? 2 * g.s[1] : size), material(g.c));
    } else if (UNIT[g.t]) { obj = new THREE.Mesh(UNIT[g.t](), material(g.c)); obj.scale.copy(scaleOf(g)); }
    else continue;
    obj.position.set(g.p[0], g.p[1], g.p[2]);
    obj.quaternion.copy(quat(g.q));
    (g.b === undefined ? scene : bodies[g.b]).add(obj);
  }
  for (const [t, list] of Object.entries(inst)) {
    const im = new THREE.InstancedMesh(UNIT[t](), new THREE.MeshLambertMaterial({ color: 0xffffff }), list.length);
    list.forEach((g, i) => {
      m4.compose(new THREE.Vector3(g.p[0], g.p[1], g.p[2]), quat(g.q), scaleOf(g));
      im.setMatrixAt(i, m4); im.setColorAt(i, new THREE.Color(g.c[0], g.c[1], g.c[2]));
    });
    scene.add(im);
  }
  $('twinMsg').classList.add('hide');
  setView(view);
}
loadScene().catch((e) => {
  noTwin = true;
  const grid = new THREE.GridHelper(40, 80, 0x7a8796, 0xaab6c3); grid.rotation.x = Math.PI / 2; scene.add(grid);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshLambertMaterial({ color: 0xdfe6ee }));
  floor.position.z = -0.002; scene.add(floor);
  $('twinMsg').textContent = 'No campus twin here: grid = SLAM map, 1 square = 0.5 m.';
  $('twinMsg').classList.add('corner');
  $('twinMsg').classList.remove('hide');
  setView(view);
});
function showRobot(on) { bodies.forEach((b) => { b.visible = on; }); }

// ---------- ghost cars: copies of the JetAuto tinted per car, with a lock-state ring and a label
let ghostTemplate = null;
const cars3d = {};                    // id -> {group, ring, label, text}
function buildTemplate() {
  if (!bodies.length || !bodies.some((b) => b.children.length)) return null;
  scene.updateMatrixWorld(true);
  const inv = new THREE.Matrix4().copy(bodies[0].matrixWorld).invert();
  const g = new THREE.Group();
  bodies.forEach((b) => b.children.forEach((ch) => {
    const c = ch.clone();
    new THREE.Matrix4().multiplyMatrices(inv, ch.matrixWorld).decompose(c.position, c.quaternion, c.scale);
    g.add(c);
  }));
  return g;
}
function labelSprite(text, color) {
  const cv = document.createElement('canvas'); cv.width = 256; cv.height = 64;
  const x = cv.getContext('2d');
  x.fillStyle = 'rgba(10,14,19,.85)'; x.beginPath(); x.roundRect ? x.roundRect(2, 2, 252, 60, 14) : x.rect(2, 2, 252, 60); x.fill();
  x.fillStyle = color; x.fillRect(14, 22, 20, 20);
  x.fillStyle = '#e7edf4'; x.font = '600 26px -apple-system, sans-serif'; x.fillText(text, 44, 42);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false }));
  s.scale.set(0.44, 0.11, 1); s.position.z = 0.4; s.renderOrder = 10;
  return s;
}
function carObject(id) {
  if (cars3d[id]) return cars3d[id];
  const color = new THREE.Color(CAR_COLORS[id % 8]);
  const group = new THREE.Group();
  if (id !== 0) {
    ghostTemplate = ghostTemplate || buildTemplate();
    if (ghostTemplate) {
      const body = ghostTemplate.clone();
      body.traverse((o) => { if (o.isMesh) { o.material = o.material.clone(); o.material.color.lerp(color, 0.65); } });
      group.add(body);
    }
  }
  if (noTwin) {                         // no robot model without the twin: a tinted box per car
    const box = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.26, 0.12), new THREE.MeshLambertMaterial({ color }));
    box.position.z = 0.06; group.add(box);
  }
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.2, 0.26, 40), new THREE.MeshBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.9, side: THREE.DoubleSide }));
  ring.position.z = 0.012; group.add(ring);
  scene.add(group);
  return (cars3d[id] = { group, ring, label: null, text: '' });
}
function drawCars(cars, replaying = false) {
  const seen = new Set();
  for (const c of cars) {
    seen.add(c.id);
    if (c.id === 0 && !replaying) {       // the robot itself is the twin; only its ring + label here
      const o = carObject(0); o.group.position.set(c.x, c.y, 0); o.group.rotation.set(0, 0, c.yaw);
    }
    const o = carObject(c.id === 0 && replaying ? 100 : c.id);
    if (c.id === 0 && replaying && o.group.children.length < 2) {
      ghostTemplate = ghostTemplate || buildTemplate();
      if (ghostTemplate) o.group.add(ghostTemplate.clone());
    }
    o.group.visible = true;
    o.group.position.set(c.x, c.y, 0); o.group.rotation.set(0, 0, c.yaw);
    const [col, word] = LOCK[c.lock] || LOCK.NONE;
    o.ring.material.color.set(col);
    const text = `${carName(c.id)} · ${word}`;
    if (text !== o.text) {
      if (o.label) o.group.remove(o.label);
      o.label = labelSprite(text, CAR_COLORS[c.id % 8]); o.group.add(o.label); o.text = text;
    }
    if (c.id === 0) seen.add(100);
  }
  for (const [id, o] of Object.entries(cars3d)) if (!seen.has(+id)) o.group.visible = false;
  if (!replaying && cars3d[100]) cars3d[100].group.visible = false;
  if (!replaying && cars3d[0]) cars3d[0].group.visible = true;
}
function hideCars() { Object.values(cars3d).forEach((o) => { o.group.visible = false; }); }

// ---------- scenario overlay: lanes, conflict box, stop lines, the robot's lane check, blocked points
const geoLayer = new THREE.Group(); scene.add(geoLayer);
function ribbon(points, width, color, opacity, z) {
  const pos = [], idx = [];
  for (let i = 0; i < points.length; i++) {
    const a = points[Math.max(0, i - 1)], b = points[Math.min(points.length - 1, i + 1)];
    let dx = b[0] - a[0], dy = b[1] - a[1]; const n = Math.hypot(dx, dy) || 1; dx /= n; dy /= n;
    pos.push(points[i][0] - dy * width / 2, points[i][1] + dx * width / 2, z, points[i][0] + dy * width / 2, points[i][1] - dx * width / 2, z);
    if (i) { const k = 2 * i; idx.push(k - 2, k - 1, k, k - 1, k + 1, k); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
  return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false }));
}
function densify(pts, step = 0.1) {
  const out = [];
  for (let i = 0; i + 1 < pts.length; i++) {
    const [a, b] = [pts[i], pts[i + 1]], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / step));
    for (let k = 0; k < n; k++) out.push([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n]);
  }
  out.push(pts[pts.length - 1]);
  return out;
}
function drawScenario(geo, clear) {
  geoLayer.clear();
  const pathCar = {}; geo.cars.forEach((c) => { if (!(c.path in pathCar)) pathCar[c.path] = c.id; });
  geoLayer.add(ribbon(geo.zone, 2 * geo.zone_half_width, clear ? 0x22c55e : 0xef4444, 0.22, 0.006));
  for (const [pid, pts] of Object.entries(geo.paths))
    geoLayer.add(ribbon(densify(pts), 0.035, new THREE.Color(CAR_COLORS[(pathCar[pid] || 0) % 8]), 0.95, 0.01));
  for (const poly of Object.values(geo.boxes)) {
    const sh = new THREE.Shape(poly.map((p) => new THREE.Vector2(p[0], p[1])));
    const fill = new THREE.Mesh(new THREE.ShapeGeometry(sh), new THREE.MeshBasicMaterial({ color: 0xf5a524, transparent: true, opacity: 0.18, depthWrite: false, side: THREE.DoubleSide }));
    fill.position.z = 0.008; geoLayer.add(fill);
    geoLayer.add(ribbon([...poly, poly[0]], 0.025, 0xf5a524, 0.95, 0.011));
  }
  for (const s of geo.stops) {
    const c = Math.cos(s.yaw), sn = Math.sin(s.yaw), h = 0.28;
    geoLayer.add(ribbon([[s.xy[0] + sn * h, s.xy[1] - c * h], [s.xy[0] - sn * h, s.xy[1] + c * h]], 0.045, 0xffffff, 0.95, 0.012));
  }
  if (geo.blocked.length) {
    const im = new THREE.InstancedMesh(new THREE.SphereGeometry(0.035, 8, 6), new THREE.MeshBasicMaterial({ color: 0xef4444 }), geo.blocked.length);
    const m4 = new THREE.Matrix4();
    geo.blocked.forEach((p, i) => { m4.makeTranslation(p[0], p[1], 0.12); im.setMatrixAt(i, m4); });
    geoLayer.add(im);
  }
  geoLayer.visible = $('showGeo').checked;
  window.__geo = geo;
}
$('showGeo').onchange = (e) => { geoLayer.visible = e.target.checked; };

function onPose(m) {
  lastPose = m;
  if (m.bodies) m.bodies.forEach((b, i) => {
    if (!bodies[i]) return;
    bodies[i].position.set(b[0], b[1], b[2]); bodies[i].quaternion.set(b[4], b[5], b[6], b[3]);
  });
  realMarker.visible = !!m.real && (noTwin || (m.mode !== 'mirror' && !m.test));
  if (m.real) { realMarker.position.set(m.real[0], m.real[1], 0); realMarker.rotation.set(0, 0, m.real[2]); }
  followTest(!!m.test);
  if (m.test) {
    if (replay.playing) stopReplay();
    showRobot(true);
    drawCars(m.test.cars);
    renderLive(m.test, window.__geo);
    $('tLiveCard').classList.remove('hide');
  } else if (!replay.playing && +$('tSlider').value === +$('tSlider').max) {
    if (!replay.frames) { hideCars(); $('scenHud').classList.add('hide'); }
  }
  const r = m.real ? `real   ${fmt(m.real[0])} ${fmt(m.real[1])} ${fmt(m.real[2] * 57.3, 0)}°\n` : 'real   not anchored\n';
  const t = m.twin ? `twin   ${fmt(m.twin[0])} ${fmt(m.twin[1])} ${fmt(m.twin[2] * 57.3, 0)}°\n` : '';
  const c = m.cmd ? `motors ${fmt(m.cmd[0])} ${fmt(m.cmd[1])} ${fmt(m.cmd[2])}` : 'motors idle';
  $('hud').textContent = t + r + c;
  if (m.imu) {
    $('imuKv').innerHTML = kv([['roll / pitch', `${fmt(m.imu.roll * 57.3, 1)}° / ${fmt(m.imu.pitch * 57.3, 1)}°`],
      ['gyro z', `${fmt(m.imu.gz, 3)} rad/s`], ['accel', `${fmt(m.imu.ax)} ${fmt(m.imu.ay)} ${fmt(m.imu.az)} m/s²`]]);
    gyroHist.push(m.imu.gz); if (gyroHist.length > 140) gyroHist.shift();
  }
}

function onScan(m) {
  // a twin test has nothing to do with the robot's real surroundings: no lidar on the campus then
  const twinTest = lastPose && lastPose.test && lastTests && lastTests.prep && lastTests.prep.source === 'twin';
  scanPts.visible = $('showScan').checked && !twinTest;
  const pos = scanGeom.attributes.position.array, [x0, y0, th] = m.at, c = Math.cos(th), s = Math.sin(th);
  const n = Math.min(m.xy.length / 2, 1000);
  for (let i = 0; i < n; i++) {
    const x = m.xy[2 * i], y = m.xy[2 * i + 1];
    pos[3 * i] = x0 + c * x - s * y; pos[3 * i + 1] = y0 + s * x + c * y; pos[3 * i + 2] = 0.12;
  }
  scanGeom.setDrawRange(0, n); scanGeom.attributes.position.needsUpdate = true;
  drawLidar(m);
}
$('showScan').onchange = (e) => { scanPts.visible = e.target.checked; };

// ------------------------------------------------------------------ camera views
function setView(v) {
  view = v;
  document.querySelectorAll('#viewBtns button[data-view]').forEach((b) => b.classList.toggle('on', b.dataset.view === v));
  controls.enabled = v === 'orbit';
  if (v === 'orbit') { const p = robotPose(); controls.target.set(p[0], p[1], 0); camera.position.set(p[0] - 3, p[1] - 3, 3); controls.update(); }
}
document.querySelectorAll('#viewBtns button[data-view]').forEach((b) => b.onclick = () => setView(b.dataset.view));
function robotPose() {
  const c0 = lastPose && lastPose.test && lastPose.test.cars.find((c) => c.id === 0);
  if (c0) return [c0.x, c0.y, c0.yaw];
  if (lastPose && lastPose.twin) return lastPose.twin;
  if (lastPose && lastPose.real) return lastPose.real;          // no twin: follow the real robot
  return sceneInfo ? sceneInfo.home : [0, 0, 0];
}
// During a test the whole scenario is shown from above: Chase only looked ahead of the robot, so the
// ghosts coming from the sides or from behind were never on screen (Nov 28: "ghosts not moving").
function scenarioFit() {                // [x, y, height, upx, upy]: frames the running test from above
  const g = window.__geo;
  if (!g || !g.paths) return null;
  const aspect = camera.aspect || 1.5;
  if (g.frame) {
    // floor picture: its long side (the robot's direction) to the screen's right, filling the screen
    // exactly, so the projected 9 x 5 ft matches the floor even when the road is turned on the map
    const [p0, p1, p2] = g.frame;
    const ex = [p1[0] - p0[0], p1[1] - p0[1]], ey = [p2[0] - p1[0], p2[1] - p1[1]];
    const L = Math.hypot(ex[0], ex[1]), W = Math.hypot(ey[0], ey[1]);
    const cx = (p0[0] + p2[0]) / 2, cy = (p0[1] + p2[1]) / 2;
    const half = Math.max(L / 2 / aspect, W / 2);
    return [cx, cy, half / Math.tan(30 * Math.PI / 180), ey[0] / W, ey[1] / W];
  }
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const pts of Object.values(g.paths)) for (const [x, y] of pts) {
    x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y);
  }
  if (!isFinite(x0)) return null;
  const half = Math.max((x1 - x0) / 2 / aspect, (y1 - y0) / 2) + 0.8;
  return [(x0 + x1) / 2, (y0 + y1) / 2, Math.max(4, half / Math.tan(30 * Math.PI / 180)), 0, 1];
}
let viewBeforeTest = null;              // the view to go back to when the test ends
function followTest(testing) {
  if (PROJECTOR) return;                // the projector always stays on Top
  if (testing && viewBeforeTest === null) { viewBeforeTest = view; if (view !== 'top') setView('top'); }
  else if (!testing && viewBeforeTest !== null) { const v = viewBeforeTest; viewBeforeTest = null; if (view === 'top' && v !== 'top') setView(v); }
}
let camSmooth = null;
function updateCamera() {
  if (view === 'orbit') { controls.update(); return; }
  const [x, y, th] = robotPose(), c = Math.cos(th), s = Math.sin(th);
  let pos, look;
  const testing = lastPose && lastPose.test;
  const fit = (testing || PROJECTOR) && view === 'top' ? scenarioFit() : null;
  if (fit) { pos = [fit[0] - 0.01 * fit[3], fit[1] - 0.01 * fit[4], fit[2]]; look = [fit[0], fit[1], 0]; camera.fov = 60; }
  else if (view === 'top') { const h = testing ? 7.5 : 9; pos = [x, y - 0.01, h]; look = [x, y, 0]; camera.fov = 60; }
  else if (view === 'chase') { pos = [x - 1.1 * c, y - 1.1 * s, 1.0]; look = [x + 0.6 * c, y + 0.6 * s, 0.05]; camera.fov = 60; }
  else { pos = [x + 0.12 * c, y + 0.12 * s, 0.22]; look = [x + 2 * c, y + 2 * s, 0.18]; camera.fov = 58; }
  const k = view === 'fp' ? 1 : 0.15;
  camSmooth = camSmooth ? camSmooth.map((v, i) => v + k * (pos[i] - v)) : pos;
  camera.position.set(...camSmooth); camera.lookAt(...look); camera.updateProjectionMatrix();
}

// ------------------------------------------------------------------ place the robot on the map
let placing = null;
$('placeBtn').onclick = () => { placing = { stage: 'pos' }; $('placeBtn').classList.add('on'); if (view !== 'top') setView('top'); };
const ray = new THREE.Raycaster(), ground = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
function groundAt(e) {
  const r = canvas.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
  const p = new THREE.Vector3();
  return ray.ray.intersectPlane(ground, p) ? p : null;
}
canvas.addEventListener('pointerdown', (e) => {
  if (!placing) return;
  const p = groundAt(e); if (!p) return;
  placing = { stage: 'dir', x: p.x, y: p.y }; realMarker.visible = true; realMarker.position.set(p.x, p.y, 0);
});
canvas.addEventListener('pointermove', (e) => {
  if (!placing || placing.stage !== 'dir') return;
  const p = groundAt(e); if (p) realMarker.rotation.set(0, 0, Math.atan2(p.y - placing.y, p.x - placing.x));
});
canvas.addEventListener('pointerup', (e) => {
  if (!placing || placing.stage !== 'dir') return;
  const p = groundAt(e);
  const far = p && Math.hypot(p.x - placing.x, p.y - placing.y) > 0.05;
  send({ t: 'anchor', x: placing.x, y: placing.y, yaw: far ? Math.atan2(p.y - placing.y, p.x - placing.x) : robotPose()[2] });
  placing = null; $('placeBtn').classList.remove('on');
});

// ------------------------------------------------------------------ small plots
const gyroHist = [];
function drawLidar(m) {
  const cv = $('lidar'), g = cv.getContext('2d'), W = cv.width, H = cv.height, sc = W / 8;
  g.clearRect(0, 0, W, H);
  g.strokeStyle = '#1f2a36';
  for (let r = 1; r <= 4; r++) { g.beginPath(); g.arc(W / 2, H / 2, r * sc, 0, 7); g.stroke(); }
  g.fillStyle = '#ff3b5c';
  for (let i = 0; i < m.xy.length; i += 2) g.fillRect(W / 2 - m.xy[i + 1] * sc - 1, H / 2 - m.xy[i] * sc - 1, 2, 2);
  g.fillStyle = '#38bdf8'; g.fillRect(W / 2 - 4, H / 2 - 5, 8, 10);
  g.strokeStyle = '#f5a524'; g.strokeRect(W / 2 - 0.2 * sc, H / 2 - 0.35 * sc, 0.4 * sc, 0.35 * sc);
}
function drawGyro() {
  const cv = $('gyro'), g = cv.getContext('2d'), W = cv.width, H = cv.height;
  g.clearRect(0, 0, W, H);
  g.strokeStyle = '#1f2a36'; g.beginPath(); g.moveTo(0, H / 2); g.lineTo(W, H / 2); g.stroke();
  g.strokeStyle = '#22c55e'; g.beginPath();
  gyroHist.forEach((v, i) => { const y = H / 2 - v * H / 3; i ? g.lineTo(i * W / 140, y) : g.moveTo(0, y); });
  g.stroke();
}

// ------------------------------------------------------------------ render loop
function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.floor(w * renderer.getPixelRatio()) || canvas.height !== Math.floor(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
  }
}
function frame() {
  try {
    resize(); updateCamera(); renderer.render(scene, camera);
    if (!document.hidden && $('tab-sensors').classList.contains('on')) drawGyro();
  } catch (err) { pageError('3D view', err); }
  requestAnimationFrame(frame);                    // keep drawing even after an error
}
if (PROJECTOR) {
  document.body.classList.add('projector');
  $('showScan').checked = false; scanPts.visible = false;   // real room walls do not belong on the campus
  setView('top');
}
connect();
frame();
