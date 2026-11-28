// Task 14: headless smoke test of dashboard/index.html logic (no browser available). Stubs the DOM and canvas,
// loads data.js and the page script, then renders every comparison over the full timeline and exercises live mode.
const fs = require('fs'), vm = require('vm'), path = require('path');
const dir = path.join(__dirname, '..', 'dashboard');
const html = fs.readFileSync(path.join(dir, 'index.html'), 'utf8');
const script = html.slice(html.indexOf('<script>\n') + 9, html.lastIndexOf('</script>'));
let calls = 0;
const ctx = new Proxy({}, { get: (o, k) => (k in o ? o[k] : (...a) => { calls++; }), set: (o, k, v) => { o[k] = v; return true; } });
const els = {};
function el(id) {
  if (!els[id]) els[id] = { id, clientWidth: 900, height: 300, style: {}, value: '0', innerHTML: '', textContent: '',
    className: '', children: [], getContext: () => ctx, appendChild(c) { this.children.push(c); }, onclick: null };
  return els[id];
}
function run(search, events) {
  for (const k of Object.keys(els)) delete els[k];
  const sandbox = { window: { devicePixelRatio: 1 }, location: { search }, console,
    document: { getElementById: el, documentElement: {}, createElement: () => el('x' + Math.random()) },
    getComputedStyle: () => ({ getPropertyValue: () => '#123456' }), requestAnimationFrame: () => {},
    setInterval: (f) => { sandbox._iv = f; }, URLSearchParams, Math, JSON, String, Number,
    EventSource: function (u) { sandbox._es = this; } };
  sandbox.window.RAR_DATA = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'data', 'demo_data.json'), 'utf8'));
  vm.createContext(sandbox);
  vm.runInContext(script.replace("'use strict';", "'use strict';\nwindow.__t = () => t;"), sandbox);
  return sandbox;
}
const sb = run('', []);
const D = sb.window.RAR_DATA;
let n = 0;
for (let i = 0; i < D.comparisons.length; i++) {
  els['tabs'] = el('tabs');
  vm.runInContext(`comp = ${i}; render(true);`, sb);
  for (let tt = -5; tt <= 60; tt += 0.7) { vm.runInContext(`t = ${tt}; render(false);`, sb); n++; }
  vm.runInContext(`document.getElementById('play').onclick(); tick(0); tick(500);`, sb);
}
console.log('replay frames rendered:', n, 'canvas calls:', calls);
const lv = run('?live=http://127.0.0.1:8765/stream', []);
for (let k = 0; k < 50; k++) lv._es.onmessage({ data: JSON.stringify({ t: k * 0.1, pose: [k * 0.01, 0, 0], speed: 0.1,
  smoothed: 0.1, limited: 0.1, cmd_vel: 0.1, decision: k > 20 ? 'STOP_REQUIRED' : 'NORMAL', mission: 'ACTIVE',
  lidar: 'HEALTHY', odom: 'HEALTHY', imu: 'HEALTHY', yaw_rate_consistency: 'CONSISTENT' }) });
lv._iv();
console.log('live mode rendered, badge:', els['mode'].textContent);
console.log('DASHBOARD_SMOKE_OK');
