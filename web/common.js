// Shared by all pages: header, emergency banner, toasts, requests.
// Each page loads it with a script tag (src="common.js") right after
// <body>; it adds the header, emergency banner, footer and toast to the page.
// On the device, tools/build_web.py copies it (and common.css) into each page.

// Opened from disk (file://) to look at the layout: there is no device to ask
var PREVIEW = location.protocol === 'file:';

// ===========================================================================
// HEADER: edit the title and menu here. This is the only copy; all three
// pages use it, and no script changes the title text afterwards.
// (The small grey text next to the title is the board's Wi-Fi name, filled
// in from the board. Values with an id in the pages are filled in the same way.)
// ===========================================================================
var HEADER_HTML =
  '<header>' +
  ' <h1>Heater Controller<small id="devId"></small></h1>' +
  ' <nav><a href="/">Dashboard</a><a href="/program">Setpoint program</a><a href="/tune">PID tuning</a></nav>' +
  ' <div class="hstat"><span>Uptime <b id="hUptime">--</b></span><span>Viewers <b id="hViewers">--</b></span></div>' +
  ' <button class="switch" id="themeBtn" onclick="toggleTheme()" role="switch" aria-checked="false" title="Light or dark theme"><i></i><span>Dark</span></button>' +
  ' <span class="pill" id="conn">Connecting</span>' +
  '</header>' +
  '<div class="bannerwrap"><div class="banner" id="banner" role="alert">' +
  ' <div id="bannerText"></div>' +
  ' <button onclick="resetEmergency()">Reset after emergency</button>' +
  '</div></div>';

// ===========================================================================
// SHARED TEXT: names and labels used on more than one page. Edit them here.
// In the pages, <span data-label="pid"></span> shows LABELS.pid, and
// <div class="legend" data-legend="pid aux sp duty"></div> builds a plot
// legend from LEGEND (in that order). Text used on one page only is written
// in that page. Colours are in common.css; limits come from the board.
// ===========================================================================
var LABELS = {
  pid: 'Sheet',            // sensor on J4, the one the PID normally controls
  aux: 'Sample',           // sensor on J5
  sp: 'Setpoint',
  duty: 'Heater power',
  supply: '12 V supply'
};
var LEGEND = {
  pid: LABELS.pid,
  aux: LABELS.aux,
  sp: LABELS.sp,
  duty: LABELS.duty + ' (right axis)'
};
// Name of a control sensor as the board reports it ('pid' or 'aux')
function sensorName(c) { return c === 'aux' ? LABELS.aux : LABELS.pid; }

function fillLabels(root) {
  var els = (root || document).querySelectorAll('[data-label]');
  for (var i = 0; i < els.length; i++) els[i].textContent = LABELS[els[i].getAttribute('data-label')];
  var legends = (root || document).querySelectorAll('[data-legend]');
  for (var j = 0; j < legends.length; j++) {
    legends[j].insertAdjacentHTML('afterbegin', legends[j].getAttribute('data-legend').split(' ').map(function (k) {
      return '<span class="c-' + k + '">' + esc(LEGEND[k]) + '</span>';
    }).join(''));
  }
}

// ---------------------------------------------------------------- light / dark theme
// The choice is kept in the browser (localStorage), so every page and later
// visits use it. Before anyone picks, the device's own setting decides.
// Colours of both themes: common.css.
function savedTheme() { try { return localStorage.getItem('theme'); } catch (e) { return null; } }
function applyTheme(t) {
  document.documentElement.setAttribute('data-theme', t);
  var b = document.getElementById('themeBtn');
  if (b) b.setAttribute('aria-checked', t === 'dark' ? 'true' : 'false');
  // Plots read their colours when drawn: redraw them
  if (typeof drawPlot === 'function') drawPlot();
  if (typeof redraw === 'function') redraw();
}
function toggleTheme() {
  var t = document.documentElement.getAttribute('data-theme') === 'dark' ? 'light' : 'dark';
  try { localStorage.setItem('theme', t); } catch (e) {}
  applyTheme(t);
}
document.documentElement.setAttribute('data-theme', savedTheme() ||
  (window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light'));

document.body.insertAdjacentHTML('afterbegin', HEADER_HTML +
  (PREVIEW ? '<div class="bannerwrap"><p class="note">Preview from disk: no device connected, so the readings stay empty. ' +
    'For demo data run <code>python3 tools/preview_web.py</code> and open http://localhost:8000.</p></div>' : ''));
document.body.insertAdjacentHTML('beforeend', '<div class="toast" id="toast" role="status" aria-live="polite"></div>');
document.getElementById('themeBtn').setAttribute('aria-checked', document.documentElement.getAttribute('data-theme') === 'dark' ? 'true' : 'false');
document.addEventListener('DOMContentLoaded', function () {
  document.body.insertAdjacentHTML('beforeend', '<footer id="footer"></footer>');
  fillLabels();
});
var $ = function (id) { return document.getElementById(id); };

function esc(s) {
  return String(s).replace(/[&<>"']/g, function (c) {
    return {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c];
  });
}

function toast(text, bad) {
  var e = $('toast');
  e.textContent = text;
  e.className = 'toast show' + (bad ? ' bad' : '');
  clearTimeout(toast.h);
  toast.h = setTimeout(function () { e.className = 'toast' + (bad ? ' bad' : ''); }, bad ? 5000 : 2600);
}

// GET a device URL; resolves with the response text, rejects with the
// device's error text
function api(url) {
  return fetch(url, {cache: 'no-store'}).then(function (r) {
    return r.text().then(function (t) { if (!r.ok) throw new Error(t || ('HTTP ' + r.status)); return t; });
  });
}
// api() that shows the result (or the error) as a toast
function act(url, okText) {
  return api(url).then(function (t) { toast(okText || t); refreshState(); return t; })
    .catch(function (e) { toast(e.message, true); throw e; });
}

function fmtDuration(s) {
  s = Math.max(0, Math.floor(s));
  var h = Math.floor(s / 3600), m = Math.floor(s % 3600 / 60), x = s % 60;
  return h + ':' + (m < 10 ? '0' : '') + m + ':' + (x < 10 ? '0' : '') + x;
}
function fmtUptime(s) {
  var d = Math.floor(s / 86400), h = Math.floor(s % 86400 / 3600), m = Math.floor(s % 3600 / 60);
  return (d ? d + ' d ' : '') + (d || h ? h + ' h ' : '') + m + ' min';
}
// Device millis() -> local clock time, using the uptime of the last /state
function devClock(ms) {
  if (!shell.state) return '';
  var t = new Date(shell.stateAt - (shell.state.up - ms));
  return t.toLocaleTimeString([], {hour: '2-digit', minute: '2-digit', second: '2-digit'});
}
function fmtT(t, d) { return (t === null || t === undefined) ? '--' : t.toFixed(d === undefined ? 2 : d); }
// Number with d decimals, '-' when missing
function fmt(v, d) { return (v === null || v === undefined || isNaN(v)) ? '-' : Number(v).toFixed(d); }

// The message box under a page's status (id="message"); kind: '', 'good' or 'bad'
function setMessage(text, kind) { var m = $('message'); m.textContent = text; m.className = kind || ''; }

// Allowed range of a number input, from limits the board reports
function setRange(id, min, max) {
  var e = $(id);
  if (!e) return;
  if (min !== undefined && min !== null) e.min = min;
  if (max !== undefined && max !== null) e.max = max;
}
// Write a value into an element by id, if both exist (for limits in notes)
function setText(id, v) { var e = $(id); if (e && v !== undefined && v !== null) e.textContent = v; }

// ---------------------------------------------------------------- plots
// A CSS variable from common.css (plot colours and font)
function cssVar(name) { return getComputedStyle(document.body).getPropertyValue(name).trim(); }
// Round step for axis ticks: 1, 2 or 5 x 10^n
function niceStep(raw) {
  var p = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 1e-9)))), m = raw / p;
  return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * p;
}

var shell = {state: null, stateAt: 0, listeners: [], failures: 0, ownsPill: false};
function onState(fn) { shell.listeners.push(fn); if (shell.state) fn(shell.state); }

function refreshState() {
  if (PREVIEW) { setPill('Preview', ''); return Promise.resolve(null); }
  return fetch('/state', {cache: 'no-store'}).then(function (r) { return r.json(); }).then(function (s) {
    shell.state = s; shell.stateAt = Date.now(); shell.failures = 0;
    renderShell(s);
    shell.listeners.forEach(function (fn) { fn(s); });
    return s;
  }).catch(function () {
    shell.failures++;
    if (shell.failures >= 2) setPill('No connection', 'bad');
  });
}

function setPill(text, cls) { var p = $('conn'); if (p) { p.textContent = text; p.className = 'pill ' + (cls || ''); } }

function renderShell(s) {
  var d = s.device;
  $('devId').textContent = d.ssid;
  if ($('hUptime')) $('hUptime').textContent = fmtUptime(s.up / 1000);
  if ($('hViewers')) $('hViewers').textContent = d.viewers;
  $('footer').textContent = d.name + ' · ' + d.ssid + ' · firmware ' + d.fw + ' (built ' + d.built + ')';
  document.title = document.title.replace(/ · .*$/, '') + ' · ' + d.ssid;
  var sf = s.safety, b = $('banner');
  if (sf.em) {
    var when = sf.at ? ' at ' + devClock(sf.at) : '';
    var temp = (sf.temp !== null && sf.temp !== undefined) ? ', ' + LABELS.pid.toLowerCase() + ' ' + sf.temp.toFixed(1) + ' °C' : '';
    $('bannerText').innerHTML = '<b>Emergency shutdown: ' + esc(sf.reason) + esc(when) + esc(temp) + '.</b> Heater and PID are off. ' +
      'Reset is possible once the ' + LABELS.pid.toLowerCase() + ' is below ' + sf.resetBelow.toFixed(0) + ' °C (now ' + fmtT(s.temps.sheet, 1) + ' °C).';
    b.classList.add('show');
    setPill('SHUTDOWN', 'bad');
  } else {
    b.classList.remove('show');
    // The dashboard keeps its own "live / polling" label up to date every second
    if (!shell.ownsPill) setPill('Connected', 'ok');
  }
}

function resetEmergency() {
  act('/system/reset').catch(function () {});
}

function startShell(pollMs) {
  refreshState();
  setInterval(refreshState, pollMs || 5000);
}

// Highlight this page in the navigation
document.addEventListener('DOMContentLoaded', function () {
  var links = document.querySelectorAll('nav a');
  var files = {'/': 'index.html', '/program': 'program.html', '/tune': 'tune.html'};
  for (var i = 0; i < links.length; i++) {
    if (PREVIEW) {
      var file = files[links[i].getAttribute('href')];
      if (location.pathname.split('/').pop() === file) { links[i].className = 'on'; links[i].setAttribute('aria-current', 'page'); }
      links[i].setAttribute('href', file);
      continue;
    }
    if (links[i].getAttribute('href') === location.pathname) { links[i].className = 'on'; links[i].setAttribute('aria-current', 'page'); }
  }
});
