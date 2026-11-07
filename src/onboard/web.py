"""
The ground web page: status, mode and limits, over the board's own Wi-Fi access point. Standard library only.

  GET  /              — the page (no external scripts, fonts or images: it works offline on the drone's AP)
  GET  /api/status    — OnboardService.status() as JSON (no GPS coordinates, no craft name, no frames)
  POST /api/settings  — {"pin": "1234", "changes": {"mode": "active", "limits.max_roll": 0.08}}
                        200 {"changed": [...]} | 400 invalid | 403 wrong PIN | 423 locked (armed) | 429 too many PINs

Only config.EDITABLE_KEYS can be changed, only within config.HARD_CAPS, and never while the flight
controller is armed (OnboardService.locked: latched until a fresh DISARMED). Writes require
Content-Type: application/json, which a page from another origin cannot send without a CORS pre-flight
that this server never answers.
"""
from __future__ import annotations

import hmac
import json
import logging
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Optional, Tuple

from onboard.config import ConfigError
from onboard.service import SettingsLocked

log = logging.getLogger("onboard.web")

MAX_BODY = 16 * 1024
PIN_MAX_FAILS = 5
PIN_LOCKOUT_S = 30.0


class WebServer:
    def __init__(self, service, bind: str = "0.0.0.0", port: int = 8080, pin: str = "",
                 clock: Callable[[], float] = time.monotonic):
        self.service = service
        self.pin = pin or ""
        self.clock = clock
        self._fails = 0
        self._lockout_until = 0.0
        self._lock = threading.Lock()
        handler = self._make_handler()
        self.httpd = ThreadingHTTPServer((bind, int(port)), handler)
        self.httpd.daemon_threads = True
        self._thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        return int(self.httpd.server_address[1])

    def start(self) -> None:
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="web", daemon=True)
        self._thread.start()
        log.info("web page on port %d", self.port)

    def stop(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    # ------------------------------------------------------------------ logic (testable without HTTP)
    def check_pin(self, pin: Any) -> Tuple[int, str]:
        """(0, '') if allowed, else (http_status, message)."""
        if not self.pin:
            return 0, ""
        with self._lock:
            now = self.clock()
            if now < self._lockout_until:
                return 429, f"too many wrong PINs, wait {self._lockout_until - now:.0f} s"
            if isinstance(pin, str) and hmac.compare_digest(pin.encode(), self.pin.encode()):
                self._fails = 0
                return 0, ""
            self._fails += 1
            if self._fails >= PIN_MAX_FAILS:
                self._fails = 0
                self._lockout_until = now + PIN_LOCKOUT_S
            return 403, "wrong PIN"

    def handle_settings(self, body: Any) -> Tuple[int, dict]:
        if not isinstance(body, dict) or not isinstance(body.get("changes"), dict):
            return 400, {"error": "expected {\"pin\": …, \"changes\": {…}}"}
        code, msg = self.check_pin(body.get("pin"))
        if code:
            return code, {"error": msg}
        try:
            changed = self.service.apply_settings(body["changes"])
        except SettingsLocked as exc:
            return 423, {"error": str(exc)}
        except ConfigError as exc:
            return 400, {"error": str(exc)}
        return 200, {"changed": changed}

    # ------------------------------------------------------------------ HTTP
    def _make_handler(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            server_version = "gesture-cine-onboard"

            def log_message(self, fmt, *args):      # no client addresses in the logs
                log.debug("web: " + fmt, *args)

            def _send(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("X-Frame-Options", "DENY")
                self.send_header("Content-Security-Policy",
                                 "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                                 "connect-src 'self'")
                self.end_headers()
                self.wfile.write(body)

            def _json(self, code: int, obj: Any) -> None:
                self._send(code, json.dumps(obj, default=str).encode("utf-8"), "application/json; charset=utf-8")

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path == "/":
                    self._send(200, PAGE.encode("utf-8"), "text/html; charset=utf-8")
                elif path == "/api/status":
                    try:
                        self._json(200, server.service.status())
                    except Exception as exc:      # the page must not crash the service
                        log.exception("status failed")
                        self._json(500, {"error": str(exc)})
                else:
                    self._json(404, {"error": "not found"})

            def do_POST(self):
                if self.path.split("?", 1)[0] != "/api/settings":
                    return self._json(404, {"error": "not found"})
                if not self.headers.get("Content-Type", "").startswith("application/json"):
                    return self._json(415, {"error": "Content-Type must be application/json"})
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    length = -1
                if not 0 < length <= MAX_BODY:
                    return self._json(400, {"error": "bad body length"})
                try:
                    body = json.loads(self.rfile.read(length).decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    return self._json(400, {"error": "body is not JSON"})
                code, obj = server.handle_settings(body)
                self._json(code, obj)

        return Handler


PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Onboard status</title>
<style>
:root{--bg:#f6f7f9;--fg:#1b1f24;--muted:#5b6470;--card:#fff;--line:#d8dde3;--ok:#1a7f37;--bad:#c62828;--warn:#9a6700}
@media (prefers-color-scheme: dark){:root{--bg:#111418;--fg:#e6e9ed;--muted:#9aa4af;--card:#1b2026;--line:#2c333b;--ok:#3fb950;--bad:#f85149;--warn:#d29922}}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 system-ui,sans-serif}
main{max-width:760px;margin:0 auto;padding:12px 16px 40px}
h1{font-size:20px;margin:8px 0 12px} h2{font-size:16px;margin:0 0 8px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px;margin:0 0 12px}
table{width:100%;border-collapse:collapse} td{padding:3px 4px;border-bottom:1px solid var(--line);vertical-align:top}
td:first-child{color:var(--muted);width:42%}
.ok{color:var(--ok);font-weight:600}.bad{color:var(--bad);font-weight:600}.warn{color:var(--warn)}
#lock{display:none;background:var(--bad);color:#fff;border-radius:10px;padding:10px 12px;margin:0 0 12px;font-weight:600}
label{display:block;margin:6px 0} input[type=number]{width:7em}
button{font:inherit;padding:8px 16px;border-radius:8px;border:1px solid var(--line);background:var(--fg);color:var(--bg)}
button:disabled{opacity:.4} #msg{margin-left:8px} .small{color:var(--muted);font-size:13px}
ul{margin:0;padding-left:18px} code{font-size:13px}
</style></head><body><main>
<h1>Onboard computer</h1>
<div id="lock"></div>
<div class="card"><h2>Status</h2><table id="st"></table></div>
<div class="card"><h2>Settings</h2>
<p class="small">Ground only. Locked while the flight controller is armed. The pilot's transmitter is always in charge:
MSP OVERRIDE off returns all sticks to the transmitter. Throttle and ARM are never controlled from here.</p>
<form id="f">
<label><input type="radio" name="mode" value="observe"> observe — recognise gestures, centred sticks only</label>
<label><input type="radio" name="mode" value="active"> active — gestures start short, limited manoeuvres</label>
<div id="lim"></div>
<div id="man"></div>
<label>PIN <input id="pin" type="password" inputmode="numeric" autocomplete="off" size="8"></label>
<button id="save" type="submit">Save</button><span id="msg"></span>
</form></div>
<div class="card"><h2>Events</h2><ul id="ev"></ul></div>
</main>
<script>
const NUM=["limits.max_roll","limits.max_pitch","limits.max_yaw","limits.max_maneuver_s","maneuvers.drony_s",
"maneuvers.orbit_s","maneuvers.follow_s","maneuvers.person_lost_s","maneuvers.yaw_gain","maneuvers.pitch_gain"];
const MAN=["DRONY","ORBIT","FOLLOW"];let built=false,dirty=false;
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
function row(k,v,c){return `<tr><td>${esc(k)}</td><td class="${c||""}">${esc(v)}</td></tr>`}
function yn(v){return v===true?"yes":v===false?"no":"unknown"}
function build(s){const L=document.getElementById("lim");const caps=s.settings.caps;
 L.innerHTML=NUM.map(k=>`<label>${k} <input type="number" step="0.01" id="${k}" min="${caps[k]?caps[k][0]:0}" max="${caps[k]?caps[k][1]:99}"> <span class="small">max ${caps[k]?caps[k][1]:""}</span></label>`).join("");
 document.getElementById("man").innerHTML="Enabled manoeuvres: "+MAN.map(m=>`<label style="display:inline;margin-right:10px"><input type="checkbox" id="m_${m}"> ${m}</label>`).join("");
 document.getElementById("f").addEventListener("input",()=>{dirty=true});built=true}
function fill(s){const v=s.settings.values;
 document.querySelectorAll("input[name=mode]").forEach(r=>r.checked=(r.value===v.mode));
 NUM.forEach(k=>document.getElementById(k).value=v[k]);
 MAN.forEach(m=>document.getElementById("m_"+m).checked=v["maneuvers.enabled"].includes(m))}
async function tick(){let s;try{s=await (await fetch("/api/status",{cache:"no-store"})).json()}catch(e){
 document.getElementById("st").innerHTML=row("service","not reachable","bad");return}
 if(!built)build(s); if(!dirty)fill(s);
 const fc=s.fc,ov=fc.override||{},cam=s.camera,r=s.recognition||{};
 const lk=document.getElementById("lock");lk.style.display=s.settings.locked?"block":"none";lk.textContent="Settings locked: "+s.settings.reason;
 document.getElementById("save").disabled=s.settings.locked;
 document.getElementById("st").innerHTML=
  row("mode",s.mode,s.mode==="active"?"warn":"")+
  row("flight controller",fc.link+(fc.error?" — "+fc.error:""),fc.link==="OK"?"ok":"bad")+
  row("firmware / MSP API",(fc.firmware||"?")+" / "+(fc.api||"?"))+
  row("armed",yn(fc.armed),fc.armed?"bad":"")+
  row("MSP OVERRIDE switch",yn(fc.msp_override_active))+
  row("MSP sending",(ov.state||"-")+" "+(ov.rate_hz!=null?ov.rate_hz.toFixed(0)+" Hz":"")+" (policy "+(fc.loss_policy||"-")+")")+
  row("battery",(fc.battery_v!=null?fc.battery_v+" V ":"")+(fc.battery_state||""))+
  row("camera",cam.state+(cam.error?" — "+cam.error:"")+" · "+cam.fps+" fps · "+cam.vision_ms+" ms",cam.state==="OK"?"ok":"bad")+
  row("hands / pose",(r.hands??"-")+" / "+yn(r.pose))+
  row("gesture state",(r.fsm_state||"-")+" · last "+(r.last_gesture||"-"))+
  row("manoeuvre",s.maneuver.running?s.maneuver.running.name:"none (hover)")+
  row("manoeuvres allowed",s.gate.ok?"yes":"no — "+s.gate.reason,s.gate.ok?"warn":"")+
  row("sticks (roll, pitch, yaw)",[s.setpoint.roll,s.setpoint.pitch,s.setpoint.yaw].join(", "))+
  row("CPU temperature",s.cpu_temp_c!=null?s.cpu_temp_c+" °C":"unknown")+
  (fc.setup_warnings||[]).map(w=>row("setup",w,"warn")).join("");
 document.getElementById("ev").innerHTML=s.events.slice().reverse().map(e=>`<li><code>${e.t}s</code> ${esc(e.kind)} ${esc(e.detail)}</li>`).join("")}
document.getElementById("f").addEventListener("submit",async ev=>{ev.preventDefault();const ch={};
 const m=document.querySelector("input[name=mode]:checked");if(m)ch.mode=m.value;
 NUM.forEach(k=>ch[k]=parseFloat(document.getElementById(k).value));
 ch["maneuvers.enabled"]=MAN.filter(x=>document.getElementById("m_"+x).checked);
 const res=await fetch("/api/settings",{method:"POST",headers:{"Content-Type":"application/json"},
  body:JSON.stringify({pin:document.getElementById("pin").value,changes:ch})});
 const j=await res.json();document.getElementById("msg").textContent=res.ok?("saved: "+(j.changed.join(", ")||"no change")):("error: "+j.error);
 if(res.ok)dirty=false;tick()});
tick();setInterval(tick,1000);
</script></body></html>
"""
