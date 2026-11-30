"""The capture page served by web_camera.WebCameraServer (kept in Python so it ships with the package).

The page runs in a browser on a machine that has the webcam. It captures frames with getUserMedia, stamps each
frame with its capture time converted to the SERVER's clock (offset measured with /time pings), JPEG-encodes it
and POSTs it to /frame. Only one upload is in flight at a time: frames captured meanwhile are skipped, so the
container always receives the freshest frame instead of a growing backlog.

Browsers allow getUserMedia only in a secure context: http://localhost:<port> works, another host needs HTTPS.
"""

PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Swarm camera</title>
<style>
  :root { --bg:#14171c; --panel:#1e232b; --line:#333b47; --text:#e6e9ee; --dim:#98a2b3; --ok:#3fb950; --warn:#d29922; --bad:#f85149; }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:14px/1.45 system-ui, sans-serif; }
  header { padding:10px 16px; border-bottom:1px solid var(--line); display:flex; gap:12px; align-items:center; flex-wrap:wrap; }
  h1 { font-size:16px; margin:0; font-weight:600; }
  main { display:grid; grid-template-columns:minmax(0,2fr) minmax(280px,1fr); gap:12px; padding:12px 16px; }
  @media (max-width: 900px) { main { grid-template-columns: 1fr; } }
  .panel { background:var(--panel); border:1px solid var(--line); border-radius:8px; padding:10px; min-width:0; }
  .panel h2 { font-size:12px; text-transform:uppercase; letter-spacing:.06em; color:var(--dim); margin:0 0 8px; font-weight:600; }
  img, video { width:100%; display:block; border-radius:4px; background:#000; }
  video { max-height:160px; object-fit:contain; margin-top:8px; }
  .pill { padding:2px 10px; border-radius:999px; font-size:12px; font-weight:600; border:1px solid var(--line); }
  .ok { color:var(--ok); border-color:var(--ok); } .warn { color:var(--warn); border-color:var(--warn); } .bad { color:var(--bad); border-color:var(--bad); }
  table { width:100%; border-collapse:collapse; font-variant-numeric:tabular-nums; }
  td, th { padding:3px 6px; text-align:left; border-bottom:1px solid var(--line); font-size:13px; }
  th { color:var(--dim); font-weight:500; }
  select, button { background:#2a313c; color:var(--text); border:1px solid var(--line); border-radius:6px; padding:6px 10px; font:inherit; }
  button { cursor:pointer; } button.danger { border-color:var(--bad); color:var(--bad); font-weight:600; }
  button:disabled { opacity:.4; cursor:default; }
  #msg { color:var(--bad); white-space:pre-wrap; } .dim { color:var(--dim); } .row { display:flex; gap:8px; flex-wrap:wrap; align-items:center; margin-bottom:8px; }
  pre { margin:0; white-space:pre-wrap; word-break:break-word; font-size:12px; color:var(--dim); max-height:180px; overflow:auto; }
</style>
</head>
<body>
<header>
  <h1>Swarm overhead camera</h1>
  <span id="camPill" class="pill warn">camera: starting</span>
  <span id="upPill" class="pill warn">upload: -</span>
  <span id="percPill" class="pill warn">perception: -</span>
  <span id="phasePill" class="pill">mission: -</span>
</header>
<main>
  <section class="panel">
    <h2>Detections (as the container sees them)</h2>
    <img id="overlay" alt="detection overlay">
    <div id="msg"></div>
  </section>
  <section>
    <div class="panel" style="margin-bottom:12px">
      <h2>Camera</h2>
      <div class="row"><select id="devices" title="camera"></select></div>
      <div id="camInfo" class="dim">-</div>
      <video id="video" autoplay playsinline muted></video>
    </div>
    <div class="panel" style="margin-bottom:12px">
      <h2>Drones</h2>
      <table><thead><tr><th>id</th><th>link</th><th>state</th><th>battery</th><th>seen</th><th>x, y, z [m]</th></tr></thead>
      <tbody id="drones"></tbody></table>
    </div>
    <div class="panel" style="margin-bottom:12px">
      <h2>Operator</h2>
      <div class="row">
        <button id="landBtn" disabled>Land all</button>
        <button id="killBtn" class="danger" disabled>KILL motors</button>
      </div>
      <div id="ctlInfo" class="dim">controls are disabled (no token configured)</div>
    </div>
    <div class="panel"><h2>Log</h2><pre id="log"></pre></div>
  </section>
</main>
<script>
"use strict";
const qs = new URLSearchParams(location.search);
const token = qs.get('token') || '';
const tk = token ? ('&token=' + encodeURIComponent(token)) : '';
const $ = id => document.getElementById(id);
const video = $('video');
let cfg = {width:1920, height:1080, fps:30, jpeg_quality:0.8, device_label:''};
let stream = null, track = null, busy = false, seq = 0, sent = 0, skipped = 0, failed = 0;
let offset = null, offsetErr = null, offsetAt = 0;      // server clock - browser clock [s]
let lastOk = 0, canvas = null, ctx = null;

function log(t) {
  const p = $('log'); p.textContent = new Date().toLocaleTimeString() + '  ' + t + '\n' + p.textContent.slice(0, 4000);
  // copy to the node's console, so camera problems show up in the launch terminal too
  fetch('/log' + (tk ? '?' + tk.slice(1) : ''), {method:'POST', body:String(t), cache:'no-store'}).catch(() => {});
}
function pill(el, cls, text) { el.className = 'pill ' + cls; el.textContent = text; }
function epochNow() { return (performance.timeOrigin + performance.now()) / 1000; }

async function syncClock() {
  let best = null;
  for (let i = 0; i < 5; i++) {
    try {
      const t0 = epochNow();
      const r = await fetch('/time', {cache:'no-store'});
      const j = await r.json();
      const t1 = epochNow();
      const rtt = t1 - t0;
      if (best === null || rtt < best.rtt) best = {rtt, off: j.t - (t0 + t1) / 2};
    } catch (e) { /* server away: keep the old offset */ }
  }
  if (best && (offsetErr === null || best.rtt / 2 <= offsetErr * 1.5 || performance.now() - offsetAt > 20000)) {
    offset = best.off; offsetErr = best.rtt / 2; offsetAt = performance.now();
  }
}

async function listDevices() {
  const all = (await navigator.mediaDevices.enumerateDevices()).filter(d => d.kind === 'videoinput');
  const sel = $('devices');
  const want = localStorage.getItem('swarmCamLabel');
  sel.innerHTML = '';
  for (const d of all) {
    const o = document.createElement('option');
    o.value = d.deviceId; o.textContent = d.label || 'camera';
    if (track && track.getSettings().deviceId === d.deviceId) o.selected = true;
    sel.appendChild(o);
  }
  return {all, want};
}

async function startCamera(deviceId) {
  if (stream) stream.getTracks().forEach(t => t.stop());
  const c = {width:{ideal:cfg.width}, height:{ideal:cfg.height}, frameRate:{ideal:cfg.fps}};
  if (deviceId) c.deviceId = {exact: deviceId};
  stream = await navigator.mediaDevices.getUserMedia({video:c, audio:false});
  track = stream.getVideoTracks()[0];
  video.srcObject = stream;
  await video.play();
  // best effort: a fixed focus / exposure keeps the lens model and the motion blur constant
  const locked = [];
  try {
    const caps = track.getCapabilities ? track.getCapabilities() : {};
    const adv = {};
    if (caps.focusMode && caps.focusMode.includes('manual')) { adv.focusMode = 'manual'; locked.push('focus'); }
    if (caps.whiteBalanceMode && caps.whiteBalanceMode.includes('manual')) { adv.whiteBalanceMode = 'manual'; locked.push('white balance'); }
    if (Object.keys(adv).length) await track.applyConstraints({advanced:[adv]});
  } catch (e) { log('could not lock focus/white balance: ' + e.message); }
  const s = track.getSettings();
  $('camInfo').textContent = `${track.label} | ${s.width}x${s.height} @ ${Math.round(s.frameRate || 0)} fps` +
    (locked.length ? ` | locked: ${locked.join(', ')}` : ' | focus/exposure: automatic');
  localStorage.setItem('swarmCamLabel', track.label);
  track.onended = () => { pill($('camPill'), 'bad', 'camera: lost'); log('camera track ended'); setTimeout(boot, 1000); };
  pill($('camPill'), 'ok', 'camera: ' + s.width + 'x' + s.height);
  log(`opened: "${track.label}" ${s.width}x${s.height} @ ${Math.round(s.frameRate || 0)} fps`);
  canvas = document.createElement('canvas'); canvas.width = s.width; canvas.height = s.height;
  ctx = canvas.getContext('2d', {alpha:false, desynchronized:true});
  await listDevices();
}

function upload(captureEpoch) {
  if (busy || !ctx || video.readyState < 2) { skipped++; return; }
  busy = true;
  const w = video.videoWidth, h = video.videoHeight;
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  ctx.drawImage(video, 0, 0, w, h);
  canvas.toBlob(async blob => {
    try {
      if (!blob) throw new Error('JPEG encoding failed');
      let q = `/frame?seq=${seq++}&w=${w}&h=${h}`;
      if (offset !== null) q += `&t=${(captureEpoch + offset).toFixed(4)}&err=${offsetErr.toFixed(4)}`;
      const r = await fetch(q + tk, {method:'POST', body:blob, headers:{'Content-Type':'image/jpeg'}, cache:'no-store'});
      if (!r.ok) throw new Error('HTTP ' + r.status);
      sent++; lastOk = performance.now();
    } catch (e) {
      failed++;
      if (failed % 30 === 1) log('upload failed: ' + e.message);
    } finally { busy = false; }
  }, 'image/jpeg', cfg.jpeg_quality);
}

function captureLoop() {
  if ('requestVideoFrameCallback' in HTMLVideoElement.prototype) {
    const step = (now, meta) => {
      // captureTime is on the performance timeline; fall back to the presentation time of this frame
      const ts = (meta && (meta.captureTime || meta.expectedDisplayTime)) || now;
      upload((performance.timeOrigin + Math.min(ts, performance.now())) / 1000);
      video.requestVideoFrameCallback(step);
    };
    video.requestVideoFrameCallback(step);
  } else {
    setInterval(() => upload(epochNow()), 1000 / cfg.fps);
  }
}

async function refreshStatus() {
  try {
    const s = await (await fetch('/status', {cache:'no-store'})).json();
    const p = s.perception || {};
    pill($('percPill'), p.ready ? 'ok' : 'warn', 'perception: ' + (p.ready ? `ready, ${p.fps || 0} fps` : (p.reason || 'not ready')));
    pill($('phasePill'), '', 'mission: ' + (s.mission_phase || '-'));
    $('msg').textContent = p.error || '';
    const rows = [];
    for (const [d, v] of Object.entries(s.drones || {})) {
      const pos = v.position ? v.position.map(x => x.toFixed(2)).join(', ') : '-';
      const seen = v.seen_age_s == null ? 'never' : (v.seen_age_s < 0.5 ? 'yes' : v.seen_age_s.toFixed(1) + ' s ago');
      rows.push(`<tr><td>${d}</td><td class="${v.link_ok ? 'ok' : 'bad'}">${v.link_ok ? 'ok' : 'down'}</td><td>${v.state || '-'}</td>` +
                `<td>${v.battery_v == null ? '-' : v.battery_v.toFixed(2) + ' V'}</td><td>${seen}</td><td>${pos}</td></tr>`);
    }
    $('drones').innerHTML = rows.join('');
    const on = !!s.controls_enabled && !!token;
    $('landBtn').disabled = $('killBtn').disabled = !on;
    $('ctlInfo').textContent = on ? 'Land all: controlled descent. KILL: motors off immediately (drones fall).' :
      (s.controls_enabled ? 'open this page with ?token=... to enable the controls' : 'controls are disabled (no token configured)');
  } catch (e) { pill($('percPill'), 'bad', 'container unreachable'); }
  const age = (performance.now() - lastOk) / 1000;
  pill($('upPill'), lastOk && age < 1 ? 'ok' : 'bad', `upload: ${sent} sent, ${skipped} skipped, ${failed} failed` +
       (offsetErr !== null ? `, clock +-${(offsetErr * 1000).toFixed(1)} ms` : ', clock unsynced'));
  const hidden = document.visibilityState !== 'visible';
  if (hidden && !refreshStatus.wasHidden) log('this tab is hidden: the browser may throttle the camera');
  refreshStatus.wasHidden = hidden;
}

async function control(cmd, question) {
  if (!confirm(question)) return;
  try {
    const r = await fetch('/control?cmd=' + cmd + tk, {method:'POST'});
    log(cmd + ': ' + (r.ok ? 'sent' : 'refused (HTTP ' + r.status + ')'));
  } catch (e) { log(cmd + ' failed: ' + e.message); }
}

async function boot() {
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    pill($('camPill'), 'bad', 'camera: blocked');
    $('msg').textContent = 'This browser will not give camera access to this page.\nOpen it as http://localhost:' +
      (location.port || '8080') + ' on the machine that has the webcam, or serve it over HTTPS.';
    return;
  }
  try {
    try { cfg = await (await fetch('/config', {cache:'no-store'})).json(); } catch (e) { log('using default camera settings'); }
    await startCamera(null);
    const {all, want} = await listDevices();
    // RealSense cameras expose grey depth / IR devices beside the colour one. Every label says "Depth Camera" and
    // some say "with RGB Module", so classify by the stream word at the END of the label (before "(8086:0b5c)"):
    // "... RGB" = colour, "... Depth" / "... Infrared" = grey (never auto-picked).
    const tail = d => d.label.replace(/\(\s*[0-9a-f]{4}\s*:\s*[0-9a-f]{4}\s*\)\s*$/i, '').trim();
    const isColour = d => /\b(rgb|colou?r)$/i.test(tail(d));
    const grey = d => /\b(depth|infrared|ir)$/i.test(tail(d));
    log('cameras found: ' + all.map(d => `[${grey(d) ? 'grey' : isColour(d) ? 'colour' : '?'}] "${d.label}"`).join('  |  '));
    // camera.device_label in hardware.yaml (part of the name) overrides every automatic choice
    const named = cfg.device_label ? all.find(d => d.label.toLowerCase().includes(cfg.device_label.toLowerCase())) : null;
    if (cfg.device_label && !named) log(`camera.device_label "${cfg.device_label}" matches none of the cameras above`);
    const preferred = named || all.find(d => d.label === want && !grey(d)) ||
      all.find(d => /realsense/i.test(d.label) && isColour(d)) ||
      all.find(d => /c920|logitech/i.test(d.label)) ||
      (all.some(d => d.deviceId === track.getSettings().deviceId && grey(d)) ? all.find(d => !grey(d)) : null);
    if (preferred && track.getSettings().deviceId !== preferred.deviceId) {
      log(`switching to "${preferred.label}"`);
      try { await startCamera(preferred.deviceId); }
      catch (e) { log(`could not open "${preferred.label}": ${e.name}: ${e.message}`); throw e; }
    }
    log('camera in use: "' + track.label + '"');
  } catch (e) {
    log('camera error: ' + e.name + ': ' + e.message);
    pill($('camPill'), 'bad', 'camera: ' + e.name);
    $('msg').textContent = 'Camera error: ' + e.message + '\nAllow camera access for this page and reload.';
    setTimeout(boot, 3000);
  }
}

$('devices').onchange = e => startCamera(e.target.value).catch(err => log('camera switch failed: ' + err.message));
$('landBtn').onclick = () => control('land', 'Land every drone now?');
$('killBtn').onclick = () => control('kill', 'KILL: stop all motors immediately? Flying drones will fall.');
setInterval(() => { $('overlay').src = '/overlay.jpg?n=' + Date.now(); }, 250);
setInterval(refreshStatus, 500);
setInterval(syncClock, 2000);
if (navigator.wakeLock) navigator.wakeLock.request('screen').catch(() => {});
syncClock().then(boot).then(captureLoop);
</script>
</body>
</html>
"""
