"""Preview of the web pages with made-up device data, no board needed.

    python3 tools/preview_web.py [port] [--interval MS]   then open http://localhost:8000

Serves the page sources from web/ (edit and reload: no build step) and answers
/state, /events, /logs, /tune/status, /program/status and the buttons with fake
data. Emergency stop and Reset work, so the shutdown banner can be seen.

The fake device takes a noisy raw sample every UPDATE_INTERVAL_MS (below, or
--interval). Like the board, it sends the live data over a WebSocket every
0.5 s, with every row since the last update: each raw sample with averaging off
(the dashboard's Data logging card), the mean of N raw samples with averaging on,
at most PLOT_MAX_ROWS rows per update (src/plot_stream.cpp), thinned evenly past
that. The WebSocket is on the page port + 1 (the board uses 81, which needs root
on a PC); the page connects there when it is not on port 80.
"""
import argparse, base64, hashlib, struct, http.server, json, time, math, random, socket, socketserver, sys, threading, urllib.parse, os

# =============================================================================
# UPDATE_INTERVAL_MS: time between raw samples of the fake device, in
# milliseconds. --interval on the command line overrides it.
# =============================================================================
UPDATE_INTERVAL_MS = 100
WEB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web")
_args = argparse.ArgumentParser(description="Preview of the web pages with made-up device data")
_args.add_argument("port", nargs="?", type=int, default=8000)
_args.add_argument("--interval", type=float, default=UPDATE_INTERVAL_MS, metavar="MS",
                   help="time between raw samples, ms (default %(default)s)")
_args = _args.parse_args()
PORT = _args.port
UPDATE_INTERVAL_MS = max(1.0, _args.interval)

# Names and limits as the firmware has them, read from src/ so the firmware stays
# the only copy: a change there shows up here too
SRC = os.path.join(os.path.dirname(WEB), "src")
def _src(fname, name, default):
    import re
    try:
        text = open(os.path.join(SRC, fname)).read()
    except OSError:
        return default
    m = re.search(r'#define\s+%s\s+"([^"]*)"' % name, text)
    if m:
        return m.group(1)
    m = re.search(r'\b%s\s*=\s*([0-9.]+)' % name, text)
    return float(m.group(1)) if m else default
def _config(name, default):
    return _src("device_config.h", name, default)
HC, DM, TU, PR = "heater_controller.cpp", "data_manager.cpp", "tuning.cpp", "program.cpp"
MAX_TEMP = _src(HC, "MAX_SAFE_TEMPERATURE", 130)
MAX_MIN = _src(HC, "MAX_HEATER_TIME", 21600000) / 60000
TUNE_MAX = _src(TU, "TUNE_MAX_TEMP", 120)
TUNE_LIM = {"maxPower": _src(TU, "TUNE_MAX_POWER", 80), "minStep": _src(TU, "TUNE_MIN_STEP_POWER", 2),
            "minPhase": _src(TU, "MIN_PHASE_MS", 120000) / 60000, "settleSlope": _src(TU, "SETTLE_SLOPE_C_PER_MIN", 0.15),
            "phaseMin": _src(TU, "MIN_PHASE_LIMIT_MIN", 3), "phaseMax": _src(TU, "MAX_PHASE_LIMIT_MIN", 20),
            "testMax": 55, "spMin": _src(TU, "TUNE_MIN_SETPOINT", 20), "spMax": TUNE_MAX - 5,
            "spCount": _src(TU, "TUNE_MAX_SETPOINTS", 4), "holdMin": _src(TU, "TUNE_MIN_HOLD_MIN", 1),
            "holdMax": _src(TU, "TUNE_MAX_HOLD_MIN", 15), "holdTotal": _src(TU, "TUNE_MAX_SETPOINT_TOTAL_MIN", 54)}
PROG_LIM = {"minTemp": _src(PR, "PROGRAM_MIN_TEMP", 20), "maxTemp": _src(PR, "PROGRAM_MAX_TEMP", 120),
            "minHold": _src(PR, "PROGRAM_MIN_HOLD_MIN", 0.5), "maxHold": _src(PR, "PROGRAM_MAX_HOLD_MIN", 360),
            "maxSteps": _src(PR, "PROGRAM_MAX_STEPS", 100)}
T0 = time.time()
EM = {'on': False}
def up(): return int((time.time() - T0) * 1000) + 3600_000
# Averaging as set from the dashboard (/averaging?enabled=&n=)
AVG = {'on': False, 'n': int(_src(DM, "DEFAULT_AVERAGE_SAMPLES", 32))}

def raw_sample(j):
    """Raw sample j (taken at j * UPDATE_INTERVAL_MS): slow waves plus noise."""
    t = j * UPDATE_INTERVAL_MS / 1000
    r = random.Random(j)
    return (68 + 0.03 * math.sin(t / 5) + r.gauss(0, 0.02),
            67 + 0.01 * math.sin(t / 9) + r.gauss(0, 0.01))

def raw_index():
    """Index of the newest raw sample taken so far."""
    return int((time.time() - T0) * 1000 // UPDATE_INTERVAL_MS)

def reading():
    """The latest row: one raw sample, or the mean of the last N."""
    n = AVG['n'] if AVG['on'] else 1
    k = raw_index() // n
    js = range(k * n - n, k * n)
    return k, sum(raw_sample(j)[0] for j in js) / n, sum(raw_sample(j)[1] for j in js) / n

VIEWERS = {'n': 0}
PS = "plot_stream.cpp"
PLOT_MAX_ROWS = int(_src(PS, "PLOT_MAX_ROWS", 100))

def state():
    k, sheet, sample = reading()
    return {"up": up(), "ev": 3,
      "device": {"name": _config("DEVICE_NAME", "Heater Controller"), "fw": _config("FW_VERSION", "1.0.0"), "built": "Dec 15 2026 22:30:00", "ssid": "HeaterCtl-3F2A", "ip": "192.168.4.1", "viewers": VIEWERS['n'], "stations": 2, "heap": 21456},
      "temps": {"sheet": None if EM['on'] and False else round(sheet, 2), "sample": round(sample, 2), "supply": 12.06, "supplyLow": False, "sheetAdc": 2291, "sampleAdc": 2604, "supplyAdc": 3102},
      "heater": {"duty": 0 if EM['on'] else 31.4, "runtime": 2530, "maxMin": MAX_MIN, "manual": False, "maxTemp": MAX_TEMP},
      "pid": {"on": not EM['on'], "target": 68.0, "kp": 2.3, "ki": 0.045, "kd": 0.0, "p": 0.41, "i": 30.95, "d": 0.0, "out": 31.4, "err": 0.18, "ctl": "pid", "limit": 120, "limitMin": _src(HC, "MIN_SHEET_LIMIT", 40), "limitMax": _src(HC, "MAX_SHEET_LIMIT", 125), "limited": False, "fault": ""},
      "log": {"on": True, "file": "data_3.log", "rows": 12604 + k, "avg": AVG['on'], "avgN": AVG['n'], "avgMin": _src(DM, "MIN_AVERAGE_SAMPLES", 2), "avgMax": _src(DM, "MAX_AVERAGE_SAMPLES", 100), "maxFileMB": _src(DM, "MAX_FILE_SIZE", 50e6) / 1e6},
      "safety": {"em": EM['on'], "reason": "over-temperature" if EM['on'] else "", "at": up() - 60000 if EM['on'] else 0, "temp": 131.2 if EM['on'] else None, "resetBelow": 120, "stallCuts": 0},
      "plot": {"cap": PLOT_MAX_ROWS, "max": PLOT_MAX_ROWS, "lastMs": 0.0, "maxMs": 0.0, "budgetMs": _src(PS, "PLOT_SEND_BUDGET_US", 20000) / 1000, "lost": 0, "cycleMs": UPDATE_INTERVAL_MS},
      "program": False, "tuning": False}
class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def send(self, code, body, ctype='text/plain', gz=False):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(code); self.send_header('Content-Type', ctype)
        if gz: self.send_header('Content-Encoding', 'gzip')
        self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        u = urllib.parse.urlparse(self.path); p = u.path
        pages = {'/': 'index.html', '/tune': 'tune.html', '/program': 'program.html'}
        name = pages.get(p, p.lstrip('/'))
        if name in os.listdir(WEB):
            ctype = {'.html': 'text/html', '.css': 'text/css', '.js': 'text/javascript'}[os.path.splitext(name)[1]]
            return self.send(200, open(os.path.join(WEB, name), 'rb').read(), ctype + '; charset=utf-8')
        if p == '/state': return self.send(200, json.dumps(state()), 'application/json')
        if p == '/events':
            n = up(); return self.send(200, json.dumps({"seq": 3, "now": n, "ev": [[1, 1000, "Device started (firmware 1.0.0)"], [2, n - 300000, "Logging started: data_3.log"], [3, n - 1000, "EMERGENCY SHUTDOWN: over-temperature (sheet 131.2 C)" if EM['on'] else "Setpoint 60.00 -> 65.00 C"]]}), 'application/json')
        if p == '/logs': return self.send(200, json.dumps({"sd": True, "current": "data_3.log", "files": [{"name": "data.log", "size": 300000}, {"name": "data_3.log", "size": 4800000}, {"name": "data_2.log", "size": 48200000}]}), 'application/json')
        if p == '/averaging':
            q = urllib.parse.parse_qs(u.query)
            AVG['on'] = q.get('enabled', ['0'])[0] == '1'
            try: AVG['n'] = int(min(_src(DM, "MAX_AVERAGE_SAMPLES", 100), max(_src(DM, "MIN_AVERAGE_SAMPLES", 2), int(q.get('n', [AVG['n']])[0]))))
            except ValueError: pass
            return self.send(200, 'Averaging %s (%d raw samples per reading, one every %.0f ms)' %
                             ('on' if AVG['on'] else 'off', AVG['n'], UPDATE_INTERVAL_MS * (AVG['n'] if AVG['on'] else 1)))
        if p == '/emergency': EM['on'] = True; return self.send(200, 'Emergency stop: heater off.')
        if p == '/system/reset': EM['on'] = False; return self.send(200, 'Emergency state cleared.')
        if p == '/tune/status': return self.send(200, json.dumps({"state": "idle", "test": "none", "message": "Idle", "running": False, "elapsed": 0, "count": 0, "gen": 1, "interval": 1, "maxSamples": 600, "duty": 31.4, "pidEnabled": True, "target": 65, "kp": 2.3, "ki": 0.045, "kd": 0, "control": "pid", "sheetLimit": 120, "sheetLimited": False, "maxTemp": TUNE_MAX, "lim": TUNE_LIM, "emergency": EM['on']}), 'application/json')
        if p == '/tune/setpoint':   # Same checks as handleTuneSetpoint (src/tuning.cpp); no test runs
            q = urllib.parse.parse_qs(u.query)
            sps = [x.strip() for x in q.get('sp', [''])[0].split(',') if x.strip()]
            if len(sps) > TUNE_LIM['spCount']: return self.send(400, 'At most %d setpoints per test' % TUNE_LIM['spCount'])
            if not sps: return self.send(400, 'No setpoints given')
            return self.send(200, 'Setpoint 1 of %d: %.1f C (preview: no test runs)' % (len(sps), float(sps[0])))
        if p == '/tune/data': return self.send(200, '{"gen":1,"from":0,"count":0,"s":[]}', 'application/json')
        if p == '/program/status':
            return self.send(200, json.dumps({"state": "idle", "message": "No program", "running": False, "active": False, "step": 0, "count": 0, "stepElapsed": 0, "stepRemaining": 0, "totalTime": 0, "totalRemaining": 0, "elapsed": 0, "listId": 0, "endAction": "off", "stopLog": True, "pidTemp": 68, "auxTemp": 67, "timestamp": up(), "target": 65, "duty": 31.4, "pidEnabled": True, "control": "pid", "kp": 2.3, "ki": 0.045, "kd": 0, "sheetLimit": 120, "sheetLimited": False, "logging": True, "logFile": "data_3.log", "averaging": AVG['on'], "averageSamples": AVG['n'], "maxHeaterMinutes": MAX_MIN, "lim": PROG_LIM, "heaterRuntime": 2530, "emergency": EM['on'], "tuning": False}), 'application/json')
        if p in ('/program/steps', '/program/saved'): return self.send(200, '{"listId":0,"hold":5,"end":"off","stopLog":true,"steps":[]}', 'application/json')
        return self.send(200, 'Done (preview: nothing was sent to a board)')

# ---------------------------------------------------------------- WebSocket (port + 1)
# The same message the board sends every 0.5 s (web_interface.cpp sendWebUpdate
# and plot_stream.cpp appendPlotBatch).
def stats(vals):
    """[n, mean, sd, min, max] of a list of temperatures, as the board sends it."""
    v = [x for x in vals if x is not None]
    if not v: return [0]
    m = sum(v) / len(v)
    sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0
    return [len(v), round(m, 3), round(sd, 4), round(min(v), 2), round(max(v), 2)]

def update_message(rows, raw):
    """rows: [(ms, sheet, sample)] since the last update; raw: the raw samples in it."""
    s = state()
    n = len(rows)
    cap = PLOT_MAX_ROWS
    sent = [r for i, r in enumerate(rows) if n <= cap or i * cap % n < cap]
    # Rows as the board sends them: a binary frame after the update (plot_stream.cpp)
    binf, prev = b'', sent[0][0] if sent else 0
    if sent: binf = struct.pack('<I', sent[0][0] & 0xFFFFFFFF)
    for t, a, b in sent:
        binf += struct.pack('<Hhh', min(65535, t - prev), round(a * 100), round(b * 100))
        prev = t
    disp = raw or [(0, s["temps"]["sheet"], s["temps"]["sample"])]
    msg = {"type": "r", "up": up(), "s": round(sum(x[1] for x in disp) / len(disp), 2), "a": round(sum(x[2] for x in disp) / len(disp), 2),
           "v": 12.06, "sp": s["pid"]["target"], "d": s["heater"]["duty"], "pid": 1 if s["pid"]["on"] else 0, "ctl": 0, "lim": 0,
           "low": 0, "log": 1, "rows": s["log"]["rows"], "em": 1 if EM['on'] else 0, "ev": s["ev"],
           "pb": len(sent), "pn": n, "ps": stats([r[1] for r in rows]), "pa": stats([r[2] for r in rows])}
    return json.dumps(msg, separators=(',', ':')), binf

def ws_frame(data):
    b = data.encode() if isinstance(data, str) else data
    n = len(b)
    head = bytes([0x81 if isinstance(data, str) else 0x82]) + (bytes([n]) if n < 126 else bytes([126]) + n.to_bytes(2, 'big') if n < 65536 else bytes([127]) + n.to_bytes(8, 'big'))
    return head + b

class WS(socketserver.BaseRequestHandler):
    def handle(self):
        req = b''
        while b'\r\n\r\n' not in req:
            chunk = self.request.recv(4096)
            if not chunk: return
            req += chunk
        key = [l.split(b':', 1)[1].strip() for l in req.split(b'\r\n') if l.lower().startswith(b'sec-websocket-key:')]
        if not key: return
        accept = base64.b64encode(hashlib.sha1(key[0] + b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
        self.request.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
        VIEWERS['n'] += 1
        try:
            j = raw_index()      # Next raw sample to send
            pending = []         # Raw samples of a row being averaged
            while True:
                time.sleep(0.5)
                end = raw_index()
                raw = [(int(i * UPDATE_INTERVAL_MS) + 3600_000,) + raw_sample(i) for i in range(j, end)]
                j = end
                rows = []
                n = AVG['n'] if AVG['on'] else 1
                for r in raw:
                    pending.append(r)
                    if len(pending) >= n:
                        rows.append((pending[-1][0], sum(x[1] for x in pending) / len(pending), sum(x[2] for x in pending) / len(pending)))
                        pending = []
                if n == 1: pending = []
                text, binf = update_message(rows, raw)
                self.request.sendall(ws_frame(text) + (ws_frame(binf) if binf else b''))
        except OSError:
            pass
        finally:
            VIEWERS['n'] -= 1

class WSServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

threading.Thread(target=WSServer(('127.0.0.1', PORT + 1), WS).serve_forever, daemon=True).start()
print('Preview on http://localhost:%d (WebSocket on %d), a raw sample every %g ms (Ctrl+C to stop)' % (PORT, PORT + 1, UPDATE_INTERVAL_MS))
http.server.ThreadingHTTPServer(('127.0.0.1', PORT), H).serve_forever()
