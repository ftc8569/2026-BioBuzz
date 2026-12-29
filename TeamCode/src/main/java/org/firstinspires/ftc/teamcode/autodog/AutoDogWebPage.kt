package org.firstinspires.ftc.teamcode.autodog

/**
 * The page of [AutoDogWeb]. One file with its style and script inside: the robot's Wi-Fi
 * has no internet. The script has no dollar signs, so that it can sit in a Kotlin string.
 */
object AutoDogWebPage {
    val HTML = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Auto Dog Diagnostics</title>
<style>
  body { margin: 0; font: 14px/1.4 system-ui, sans-serif; background: #14171c; color: #e6e9ee; }
  header { padding: 8px 12px; background: #1d222a; display: flex; flex-wrap: wrap; gap: 6px 18px; align-items: baseline; }
  header b { font-size: 16px; }
  #status span { margin-right: 14px; white-space: nowrap; }
  .bad { color: #ff7b72; } .ok { color: #7ee787; }
  main { display: grid; grid-template-columns: minmax(0, 3fr) minmax(0, 2fr); gap: 10px; padding: 10px; }
  @media (max-width: 900px) { main { grid-template-columns: minmax(0, 1fr); } }
  section { background: #1d222a; border-radius: 6px; padding: 8px; }
  h2 { font-size: 13px; margin: 0 0 6px; color: #9aa4b2; font-weight: 600; text-transform: uppercase; letter-spacing: .04em; }
  canvas { width: 100%; height: auto; display: block; background: #000; border-radius: 4px; }
  #map { background: #262c36; }
  table { border-collapse: collapse; width: 100%; }
  td, th { padding: 2px 8px 2px 0; text-align: left; }
  td.n { text-align: right; font-variant-numeric: tabular-nums; }
  #params, #camset { display: grid; grid-template-columns: repeat(auto-fill, minmax(170px, 1fr)); gap: 6px 12px; }
  #params label, #camset label { display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  #camset input[type=number], #params input[type=number], #params input[type=text] { width: 72px; background: #0e1116; color: #e6e9ee; border: 1px solid #3a4250; border-radius: 4px; padding: 3px 5px; font: inherit; }
  #params .group { grid-column: 1 / -1; color: #9aa4b2; margin-top: 4px; font-weight: 600; }
  #camset label.changed input, #params label.changed input { border-color: #f2cc60; }
  #msg, #cmsg { min-height: 1.4em; }
  #exposure { display: flex; align-items: center; gap: 10px; margin: 4px 0 8px; }
  #exposure input { flex: 1; min-width: 0; height: 28px; }
  #exposure output { min-width: 64px; text-align: right; font-variant-numeric: tabular-nums; }
  button { font: inherit; background: #2f3743; color: #e6e9ee; border: 1px solid #3a4250; border-radius: 4px; padding: 3px 10px; }
</style></head><body>
<header><b>Auto Dog Diagnostics</b><div id="status">connecting...</div>
  <label><input type="checkbox" id="pause"> pause</label></header>
<main>
  <section><h2>Camera, as the detector sees it</h2><canvas id="cam" width="1280" height="720"></canvas>
    <div id="seen"></div>
    <h2 style="margin-top:10px">Camera settings (apply at once while camLock is on; 0: the camera's own choice)</h2>
    <label id="exposure">Exposure <input type="range" id="expbar" min="0.5" max="50" step="0.5"><output id="expval"></output></label>
    <div id="cmsg"></div><div id="camset"></div><div id="camlim"></div></section>
  <section><h2>Field map (meters, origin at a field corner)</h2><canvas id="map" width="600" height="600"></canvas>
    <div id="aim"></div></section>
  <section><h2>Detections that the tracker rejected, this frame</h2>
    <table id="rej"></table>
    <h2 style="margin-top:10px">Tracks</h2><div id="tracks"></div></section>
  <section><h2>Detector thresholds (apply at once; HSV: H 0-180, S and V 0-255)</h2>
    <div id="msg"></div><div id="params"></div></section>
</main>
<script>
var COLORS = { Y: '#ffd500', R: '#ff4d4d', B: '#4da3ff' };
var REASONS = ['projection', 'field', 'ramp', 'robot', 'raised'];
var WHY = { projection: 'above the horizon or too far', field: 'outside the field walls', ramp: 'on a ramp',
  robot: 'inside the robot', raised: 'too big for a floor ball there: in the air, on a robot, in the HIVE' };
var state = null, img = new Image(), imgN = -1, built = false, lastOk = 0;
function el(id) { return document.getElementById(id); }
function get(url, done) {
  var x = new XMLHttpRequest(); x.open('GET', url); x.timeout = 2500;
  x.onload = function () { done(x.status === 200 ? x : null); };
  x.onerror = x.ontimeout = function () { done(null); }; x.send();
}
function drawCam() {
  var c = el('cam'), g = c.getContext('2d');
  if (!img.naturalWidth) return;
  if (c.width !== img.naturalWidth) { c.width = img.naturalWidth; c.height = img.naturalHeight; }
  g.drawImage(img, 0, 0);
  if (!state) return;
  var flip = state.meta.args.rotate_180, dets = state.frame.dets, counts = { Y: 0, R: 0, B: 0 };
  g.lineWidth = 3; g.font = '600 20px system-ui, sans-serif';
  for (var i = 0; i < dets.length; i++) {
    var d = dets[i], u = flip ? c.width - 1 - d[0] : d[0], v = flip ? c.height - 1 - d[1] : d[1];
    counts[d[2]] = (counts[d[2]] || 0) + 1;
    g.strokeStyle = COLORS[d[2]] || '#fff'; g.beginPath(); g.arc(u, v, d[3] + 3, 0, 6.2832); g.stroke();
    g.fillStyle = '#fff'; g.fillText(d[2] + ' r' + Math.round(d[3]), u + d[3] + 6, v + 6);
  }
  el('seen').textContent = 'frame ' + state.frame.n + ': ' + counts.Y + ' POLLEN, ' + counts.R + ' red NECTAR, ' +
    counts.B + ' blue NECTAR' + (flip ? ' (camera upside down: detections are shown turned back)' : '');
}
function drawMap() {
  var c = el('map'), g = c.getContext('2d'), s = state, W = s.field, pad = 24, k = (c.width - 2 * pad) / W;
  function X(x) { return pad + k * x; } function Y(y) { return c.height - pad - k * y; }
  g.clearRect(0, 0, c.width, c.height);
  g.strokeStyle = '#5b6676'; g.lineWidth = 1;
  for (var i = 0; i <= 6; i++) { var t = W * i / 6;
    g.beginPath(); g.moveTo(X(t), Y(0)); g.lineTo(X(t), Y(W)); g.moveTo(X(0), Y(t)); g.lineTo(X(W), Y(t)); g.stroke(); }
  g.strokeStyle = '#c9d1d9'; g.lineWidth = 2; g.strokeRect(X(0), Y(W), k * W, k * W);
  g.strokeStyle = '#7ee787'; g.fillStyle = 'rgba(126,231,135,.15)';
  for (i = 0; i < s.flowers.length; i++) { var f = s.flowers[i];
    g.beginPath(); g.arc(X(f[0]), Y(f[1]), k * f[2], 0, 6.2832); g.fill(); g.stroke(); }
  var tk = s.tick; if (!tk) { el('aim').textContent = 'no tick yet'; return; }
  for (i = 0; i < tk.accepted.length; i++) { g.fillStyle = 'rgba(255,255,255,.5)';
    g.fillRect(X(tk.accepted[i][0]) - 2, Y(tk.accepted[i][1]) - 2, 4, 4); }
  for (i = 0; i < tk.balls.length; i++) { var b = tk.balls[i];
    g.strokeStyle = COLORS[b.color] || '#fff'; g.setLineDash(b.live ? [] : [4, 4]);
    g.beginPath(); g.arc(X(b.x), Y(b.y), 9, 0, 6.2832); g.stroke(); }
  g.setLineDash([]);
  for (i = 0; i < tk.tracks.length; i++) { var tr = tk.tracks[i];
    g.fillStyle = tr.confirmed ? (COLORS[tr.color] || '#fff') : '#8a93a0';
    g.beginPath(); g.arc(X(tr.x), Y(tr.y), tr.confirmed ? 5 : 3, 0, 6.2832); g.fill(); }
  var p = tk.pose, a = tk.aim;
  if (a) { g.strokeStyle = '#ffd500'; g.lineWidth = 2; g.beginPath(); g.moveTo(X(p[0]), Y(p[1])); g.lineTo(X(a.x), Y(a.y)); g.stroke();
    g.beginPath(); g.arc(X(a.x), Y(a.y), 13, 0, 6.2832); g.stroke(); }
  g.save(); g.translate(X(p[0]), Y(p[1])); g.rotate(-p[2]); g.fillStyle = '#fff';
  g.beginPath(); g.moveTo(14, 0); g.lineTo(-9, 9); g.lineTo(-9, -9); g.closePath(); g.fill(); g.restore();
  el('aim').textContent = 'robot at ' + p[0].toFixed(2) + ', ' + p[1].toFixed(2) + ' m, heading ' +
    (p[2] * 57.2958).toFixed(0) + ' deg. Mode ' + tk.mode + '. ' + (a ? 'Aim: ' + a.kind + ' ' + (a.color || '?') +
    ' at ' + a.x.toFixed(2) + ', ' + a.y.toFixed(2) + ' (' + a.dist.toFixed(2) + ' m away)' : 'Nothing to chase.') +
    ' Green circles: FLOWER zones, never chased.';
}
function drawText() {
  var s = state, tk = s.tick, h = '';
  h += '<span class="' + (s.camera.indexOf('NOT') >= 0 ? 'bad' : 'ok') + '">camera: ' + s.camera + '</span>';
  h += '<span>' + s.phase + '</span>';
  if (tk) h += '<span>' + tk.fps.toFixed(0) + ' frames/s</span><span>detect ' + tk.process_ms.toFixed(0) +
    ' ms</span><span>latency ' + tk.latency_ms.toFixed(0) + ' ms</span><span>motors: never driven by this OpMode</span>';
  el('status').innerHTML = h;
  var rows = '<tr><th>Why</th><th>Count</th><th></th></tr>', rj = tk ? tk.rejected : {};
  for (var i = 0; i < REASONS.length; i++) rows += '<tr><td>' + REASONS[i] + '</td><td class="n">' +
    (rj[REASONS[i]] || 0) + '</td><td>' + WHY[REASONS[i]] + '</td></tr>';
  rows += '<tr><td>accepted</td><td class="n">' + (tk ? tk.accepted.length : 0) + '</td><td>handed to the tracker</td></tr>';
  el('rej').innerHTML = rows;
  if (tk) { var n = 0; for (i = 0; i < tk.tracks.length; i++) if (tk.tracks[i].confirmed) n++;
    el('tracks').textContent = n + ' confirmed of ' + tk.tracks.length + '; ' + tk.balls.length + ' balls on the map'; }
}
function group(name) { var m = /^(yellow|red|blue|clump)/.exec(name); return m ? m[1] : 'shape and speed'; }
function buildParams(p) {
  var box = el('params'), last = ''; box.innerHTML = '';
  var names = Object.keys(p).sort(function (a, b) { return group(a) < group(b) ? -1 : group(a) > group(b) ? 1 : 0; });
  names.forEach(function (name) {
    if (group(name) !== last) { last = group(name); var gd = document.createElement('div'); gd.className = 'group'; gd.textContent = last; box.appendChild(gd); }
    var lab = document.createElement('label'), inp = document.createElement('input'), v = p[name];
    lab.appendChild(document.createTextNode(name)); inp.id = 'p_' + name;
    if (typeof v === 'boolean') { inp.type = 'checkbox'; inp.checked = v; }
    else if (typeof v === 'number') { inp.type = 'number'; inp.step = Math.round(v) === v && name.indexOf('Fill') < 0 && name.indexOf('Solidity') < 0 && name.indexOf('Fraction') < 0 && name.indexOf('Aspect') < 0 ? '1' : '0.01'; inp.value = v; }
    else { inp.type = 'text'; inp.value = v; }
    inp.onchange = function () { send(name, inp.type === 'checkbox' ? String(inp.checked) : inp.value, lab); };
    lab.appendChild(inp); box.appendChild(lab);
  });
  built = true;
}
function showParams(p) {
  if (!built) { buildParams(p); return; }
  for (var name in p) { var inp = el('p_' + name); if (!inp || inp === document.activeElement) continue;
    if (inp.type === 'checkbox') inp.checked = p[name]; else inp.value = p[name]; }
}
function send(name, value, lab) {
  var x = new XMLHttpRequest(); x.open('POST', '/set');
  x.setRequestHeader('Content-Type', 'application/x-www-form-urlencoded');
  x.onload = function () { var r = {}; try { r = JSON.parse(x.responseText); } catch (e) {}
    if (x.status === 200) { el('msg').className = 'ok'; el('msg').textContent = name + ' = ' + value; lab.className = 'changed'; showParams(r); }
    else { el('msg').className = 'bad'; el('msg').textContent = r.error || ('refused: ' + x.status); } };
  x.onerror = function () { el('msg').className = 'bad'; el('msg').textContent = 'no answer from the robot'; };
  x.send(encodeURIComponent(name) + '=' + encodeURIComponent(value));
}
var camBuilt = false;
function showCamera(c, lim) {
  Object.keys(c).forEach(function (name) {
    var inp = el('c_' + name);
    if (!camBuilt) {
      var lab = document.createElement('label'); inp = document.createElement('input'); inp.id = 'c_' + name;
      inp.type = typeof c[name] === 'boolean' ? 'checkbox' : 'number';
      if (name === 'camExposureMs') inp.step = '0.1';
      lab.appendChild(document.createTextNode(name)); lab.appendChild(inp); el('camset').appendChild(lab);
      inp.onchange = function () { sendCamera(name, inp.type === 'checkbox' ? String(inp.checked) : inp.value, lab); };
    }
    if (inp !== document.activeElement) { if (inp.type === 'checkbox') inp.checked = c[name]; else inp.value = c[name]; }
  });
  camBuilt = true;
  showExposure(c, lim);
  el('camlim').textContent = lim ? 'This camera takes: ' + Object.keys(lim).map(function (n) {
    return n + ' ' + (lim[n] ? lim[n][0] + ' to ' + lim[n][1] : 'not at all'); }).join(', ') : '';
}
// The exposure bar. It sends while it is dragged: one request at a time, and always the newest value.
var expBusy = false, expNext = null, expTouched = 0;
function expText(ms) { return ms > 0 ? ms.toFixed(1) + ' ms' : 'auto'; }
function showExposure(c, lim) {
  var r = lim && lim.camExposureMs, bar = el('expbar');
  if (r && r[1] > r[0]) { bar.min = Math.max(0.5, Math.ceil(r[0] * 2) / 2); bar.max = Math.min(50, r[1]); }
  if (expBusy || Date.now() - expTouched < 1000) return; // an older state must not pull the bar back
  if (c.camExposureMs > 0) bar.value = c.camExposureMs;
  el('expval').textContent = c.camLock ? expText(c.camExposureMs) : 'auto';
}
function sendExposure() {
  if (expBusy || expNext === null) return;
  var v = expNext, x = new XMLHttpRequest(); expNext = null; expBusy = true;
  x.open('POST', '/camera'); x.timeout = 2500;
  x.setRequestHeader('Content-Type', 'application/x-www-form-urlencoded');
  function done(ok, text) { el('cmsg').className = ok ? 'ok' : 'bad'; el('cmsg').textContent = text;
    expBusy = false; expTouched = Date.now(); sendExposure(); }
  x.onload = function () { var ok = x.status === 200; done(ok, ok ? 'camExposureMs = ' + v + ', camLock on' : 'refused: ' + x.status); };
  x.onerror = x.ontimeout = function () { done(false, 'no answer from the robot'); };
  x.send('camLock=true&camExposureMs=' + encodeURIComponent(v)); // the exposure only counts while the lock is on
}
el('expbar').oninput = function () {
  expTouched = Date.now(); expNext = this.value; el('expval').textContent = expText(Number(this.value)); sendExposure();
};
function sendCamera(name, value, lab) {
  var x = new XMLHttpRequest(); x.open('POST', '/camera');
  x.setRequestHeader('Content-Type', 'application/x-www-form-urlencoded');
  x.onload = function () { var r = {}; try { r = JSON.parse(x.responseText); } catch (e) {}
    var ok = x.status === 200; el('cmsg').className = ok ? 'ok' : 'bad';
    el('cmsg').textContent = ok ? name + ' = ' + value : r.error || ('refused: ' + x.status); if (ok) lab.className = 'changed'; };
  x.onerror = function () { el('cmsg').className = 'bad'; el('cmsg').textContent = 'no answer from the robot'; };
  x.send(encodeURIComponent(name) + '=' + encodeURIComponent(value));
}
function poll() {
  if (el('pause').checked) { setTimeout(poll, 300); return; }
  get('/state.json', function (x) {
    if (x) { try { state = JSON.parse(x.responseText); lastOk = Date.now(); } catch (e) {} }
    if (state) { if (Date.now() - lastOk > 3000) el('status').innerHTML = '<span class="bad">no answer from the robot</span>';
      else drawText(); drawMap(); showParams(state.params); showCamera(state.cameraSettings, state.cameraLimits);
      if (state.frame.n !== imgN) { imgN = state.frame.n; img.onload = drawCam; img.src = '/frame.jpg?n=' + imgN; } else drawCam(); }
    else el('status').innerHTML = '<span class="bad">no answer from the robot</span>';
    setTimeout(poll, 250);
  });
}
poll();
</script></body></html>
"""
}
