#pragma once
#include <Arduino.h>

const char controlPage[] PROGMEM = R"CAR(<!doctype html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Group55 · Leader control</title>
<style>
*{box-sizing:border-box}
:root{color-scheme:dark;--line:#334455;--dim:#adbdcb;--cyan:#72ded5;--panel:#18232f}
body{margin:0;background:#0e1721;color:#f3f5f6;font:16px/1.4 system-ui,sans-serif}
main{max-width:920px;margin:auto;padding:clamp(14px,4vw,40px)}
header,.bar,.pair{display:flex;align-items:center;justify-content:space-between;gap:12px}
header{margin-bottom:18px}h1,h2,h3,p{margin:0}
h1{font-size:clamp(24px,4vw,36px);letter-spacing:-.045em}h2{font-size:19px;letter-spacing:-.02em}
h3{font-size:14px;color:var(--dim);margin-top:18px}
#link{font-size:13px;white-space:nowrap;color:var(--dim)}#link[data-live="yes"]{color:var(--cyan)}
.grid{display:grid;grid-template-columns:1fr 1.15fr;gap:14px;align-items:start}
section{background:var(--panel);border:1px solid var(--line);border-radius:20px;padding:clamp(16px,3vw,26px);min-width:0}
.drive{border-top:4px solid var(--cyan)}.readings{border-top:4px solid #fa9b81}
#motion{color:var(--cyan);text-transform:capitalize}
#stick{position:relative;width:min(224px,65vw);aspect-ratio:1;margin:18px auto;display:block;
 border:2px solid #455b70;border-radius:50%;background:radial-gradient(circle,#213444 45%,#10202d 46%,#203545 70%);
 touch-action:none;user-select:none;-webkit-user-select:none;cursor:grab}
#stick:active{cursor:grabbing}#stick:focus-visible,button:focus-visible{outline:3px solid white;outline-offset:3px}
.axis{position:absolute;color:#93aabb;font:bold 14px system-ui;pointer-events:none}
.n,.s{left:50%;transform:translateX(-50%)}.n{top:5%}.s{bottom:5%}
.e,.w{top:50%;transform:translateY(-50%)}.e{right:6%}.w{left:6%}
#knob{position:absolute;left:50%;top:50%;width:34%;aspect-ratio:1;border-radius:50%;margin:-17% 0 0 -17%;
 background:radial-gradient(circle at 42% 35%,#8de9df,#44b8b2 70%);border:3px solid #9cece3;
 box-shadow:0 5px 12px #0007;pointer-events:none}
.hint{color:var(--dim);font-size:14px;text-align:center;margin:8px 0 12px}
button{font:inherit;cursor:pointer}.stop{background:#ffab93;border:0;color:#261811;font-weight:750;
 width:100%;min-height:44px;border-radius:10px}.stop:active{background:#f18c73}
#message{display:block;font-size:14px;color:#ffd79a;margin-top:8px}#message:empty{display:none}
.pair{margin-top:8px;align-items:stretch}.tile{flex:1;min-width:0;background:#101c27;border-radius:10px;padding:10px 12px}
.label,small{display:block;color:var(--dim);font-size:12px}.value{font-size:clamp(22px,3vw,30px);font-weight:650;font-variant-numeric:tabular-nums}
.uwb{font:14px/1.45 ui-monospace,monospace;overflow-wrap:anywhere;white-space:pre-wrap}
dl{margin:12px 0 0}dl div{display:flex;justify-content:space-between;gap:12px;border-top:1px solid var(--line);padding:6px 0;font-size:14px}dt{color:var(--dim)}dd{margin:0;text-align:right;font-variant-numeric:tabular-nums}
@media(max-width:650px){.grid{grid-template-columns:1fr}#stick{width:168px;margin:10px auto}.hint{margin:6px 0}.readings h3{margin-top:10px}}
@media(max-height:520px) and (min-width:651px){main{padding:10px}header{margin-bottom:8px}#stick{width:145px;margin:6px auto}}
</style></head>
<body><main>
<header><h1>Leader control</h1><span id="link" role="status">Connecting…</span></header>
<div class="grid"><section class="drive"><div class="bar"><h2>Drive</h2><span id="motion">—</span></div>
<div id="stick" tabindex="0" role="group" aria-label="Drive joystick" aria-describedby="hint">
<span aria-hidden="true" class="axis n">▲</span><span aria-hidden="true" class="axis s">▼</span>
<span aria-hidden="true" class="axis w">◀</span><span aria-hidden="true" class="axis e">▶</span><span id="knob"></span></div>
<p id="hint" class="hint">Drag to steer. Release to stop.<br>Focus the stick to use the arrow keys.</p>
<button class="stop" id="stop" type="button">■ &nbsp; Stop</button><output id="message" aria-live="polite"></output></section>
<section class="readings"><h2>Live sensors</h2><h3>Time of flight</h3><div class="pair">
<div class="tile"><span class="label">Left</span><span class="value" id="range0">—</span><small id="quality0"></small></div>
<div class="tile"><span class="label">Right</span><span class="value" id="range1">—</span><small id="quality1"></small></div></div>
<h3>UWB · latest message</h3><div class="pair">
<div class="tile"><span class="label">Left · J14</span><div class="uwb" id="uwb0">—</div><small id="age0"></small></div>
<div class="tile"><span class="label">Right · J15</span><div class="uwb" id="uwb1">—</div><small id="age1"></small></div></div>
<dl><div><dt>Encoders · L / R</dt><dd id="counts">—</dd></div><div><dt>Battery</dt><dd id="battery">—</dd></div>
<div><dt>PWM · L / R</dt><dd id="pwm">—</dd></div><div><dt>Motor drivers</dt><dd id="drivers">—</dd></div>
<div><dt>Last stop</dt><dd id="reason">—</dd></div></dl></section></div></main>
<script>
const $ = id => document.getElementById(id);
const stick = $("stick"), knob = $("knob");
const keys = new Set(), arrows = ["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"];
let pointer = null, active = null, cleanup = Promise.resolve(), online = false;
let x = 0, y = 0;

async function post(path, fields = {}, keepalive = false) {
  const r = await fetch(path, {method:"POST", headers:{"X-Car-Control":"1"},
    body:new URLSearchParams(fields), cache:"no-store", keepalive});
  const reply = await r.text();
  if (!r.ok) throw Error(reply);
  return reply;
}
function setAxes(dx, dy) {
  const length = Math.hypot(dx, dy);
  const unitX = length ? dx / length : 0, unitY = length ? dy / length : 0;
  const travel = (stick.clientWidth - knob.offsetWidth) / 2 * Math.min(1, length);
  knob.style.transform = "translate(" + (unitX*travel) + "px," + (-unitY*travel) + "px)";
  const magnitude = Math.min(1, Math.max(0, (length - 0.12) / 0.88));
  x = Math.round(100 * unitX * magnitude);
  y = Math.round(100 * unitY * magnitude);
}
function stop(force = false) {
  const hold = active;
  active = null;
  const captured = pointer;
  pointer = null;
  if (captured !== null && stick.hasPointerCapture(captured)) stick.releasePointerCapture(captured);
  keys.clear();
  setAxes(0, 0);
  if (hold || force) {
    const requests = [cleanup];
    if (hold) {
      // A late arm reply still belongs to this gesture. Retire that token
      // before the next gesture arms. Token-scoped stops cannot cancel a peer.
      requests.push(hold.arm.then(token => token && post("/stop", {token}, true)));
    }
    if (force) requests.push(post("/stop", {}, true));
    cleanup = Promise.allSettled(requests);
  }
}
async function start() {
  if (active || !online) return;
  $("message").textContent = "";
  const hold = {};
  active = hold;
  hold.arm = cleanup.then(() => active === hold ? post("/arm") : null);
  try {
    const token = await hold.arm;
    while (active === hold) {
      await post("/drive", {token, x, y});
      await new Promise(resolve => setTimeout(resolve, 80));
    }
  } catch (error) {
    if (active === hold) {
      stop();
      $("message").textContent = error.message;
    }
  }
}
function move(event) {
  if (event.pointerId !== pointer) return;
  const box = stick.getBoundingClientRect();
  const radius = (stick.clientWidth - knob.offsetWidth) / 2;
  setAxes((event.clientX-box.left-box.width/2)/radius, (box.top+box.height/2-event.clientY)/radius);
}
stick.onpointerdown = event => {
  if (!online || active || pointer !== null || !event.isPrimary || event.button !== 0) return;
  event.preventDefault();
  stick.focus({preventScroll:true});
  pointer = event.pointerId;
  stick.setPointerCapture(pointer);
  move(event);
  start();
};
stick.onpointermove = move;
stick.onpointerup = stick.onpointercancel = stick.onlostpointercapture = event => {
  if (event.pointerId === pointer) stop();
};
stick.oncontextmenu = event => event.preventDefault();
function keyAxes() {
  setAxes(Number(keys.has("ArrowRight")) - Number(keys.has("ArrowLeft")),
          Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")));
}
stick.onkeydown = event => {
  if (!arrows.includes(event.key)) return;
  event.preventDefault();
  if (event.repeat || !online || pointer !== null) return;
  keys.add(event.key); keyAxes(); start();
};
stick.onkeyup = event => {
  if (!keys.delete(event.key)) return;
  event.preventDefault();
  if (keys.size) keyAxes(); else stop();
};
stick.onblur = () => stop();
$("stop").onclick = () => stop(true);
window.onblur = window.onpagehide = () => stop();
document.onvisibilitychange = () => { if (document.hidden) stop(); };

function age(ms) {
  return ms < 1000 ? "Just received" : Math.floor(ms / 1000) + " s ago";
}
function render(status) {
  $("motion").textContent = status.motion;
  $("battery").textContent = (status.battery_mv / 1000).toFixed(2) + " V";
  $("counts").textContent = status.encoders.join(" / ");
  $("pwm").textContent = status.pwm.join(" / ");
  $("drivers").textContent = status.driver_ok ? "Healthy" : "Fault";
  $("reason").textContent = status.last_stop;
  for (let i = 0; i < 2; i++) {
    const t = status.tof[i], u = status.uwb[i];
    const fresh = t.age_ms !== null && t.age_ms < 1000;
    const labels = {waiting:"Waiting for sample", unavailable:"Unavailable", bus_error:"I²C error",
      invalid:"Invalid · code " + t.status, valid:fresh ? "Valid" : "Stale"};
    $("range"+i).textContent = t.state === "valid" && fresh ? t.mm + " mm" : "—";
    $("quality"+i).textContent = labels[t.state] + (t.age_ms >= 1000 ? " · " + age(t.age_ms) : "");
    $("uwb"+i).textContent = u.line ?? "Waiting for data";
    $("age"+i).textContent = u.age_ms === null ? "" : age(u.age_ms);
  }
}
async function refresh() {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 1500);
  try {
    const response = await fetch("/status", {cache:"no-store", signal:controller.signal});
    if (!response.ok) throw Error("Status unavailable");
    render(await response.json());
    online = true;
    $("link").textContent = "●  Connected";
  } catch {
    online = false; stop();
    $("link").textContent = "○  Disconnected";
    for (const id of ["motion","counts","battery","pwm","drivers","reason","range0","range1","uwb0","uwb1"]) $(id).textContent = "—";
    for (const id of ["quality0","quality1","age0","age1"]) $(id).textContent = "";
  } finally {
    $("link").dataset.live = online ? "yes" : "no";
    clearTimeout(timeout);
    setTimeout(refresh, 500);
  }
}
refresh();
</script></body></html>)CAR";
