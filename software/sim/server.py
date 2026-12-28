#!/usr/bin/env python3
"""IUB CORE dome simulator server.

Runs the real control code (core/dome_core.cpp, compiled into libdomesim) against a physical model of the dome and
serves the same HTTP interface as the wall controller's firmware:

  /                         the control screen (ui/index.html)
  /api/status               JSON status (the screen polls this)
  /api/cmd                  POST {"name": ..., "arg": ...}: the screen's buttons
  /api/v1/dome/0/...        ASCOM Alpaca Dome interface (CRITO, NINA, any ASCOM/Alpaca client)
  /management/...           Alpaca management API;  UDP 32227 answers Alpaca discovery

Only the Python standard library is needed.  Build the library first:   make -C software sim
Then:   python3 software/sim/server.py            (opens on http://localhost:11111)
        python3 software/sim/server.py --speed 10 (time runs 10x faster)
"""
import argparse, ctypes, json, os, socket, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
UI = os.path.join(HERE, "..", "ui", "index.html")


class Dome:
    def __init__(self, lib_path, speed=1.0):
        self.lib = ctypes.CDLL(lib_path)
        self.lib.sim_new.restype = ctypes.c_void_p
        self.lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_int]
        self.lib.sim_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double, ctypes.c_char_p, ctypes.c_int]
        self.lib.sim_status.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self.h = self.lib.sim_new()
        self.lock = threading.Lock()
        self.speed = speed
        self.connected = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last = time.monotonic()
        while True:
            time.sleep(0.02)
            now = time.monotonic(); dt = (now - last) * self.speed; last = now
            n = max(1, int(round(dt / 0.01)))
            with self.lock:
                self.lib.sim_step(self.h, dt / n, n)

    def cmd(self, name, arg=0.0):
        why = ctypes.create_string_buffer(128)
        with self.lock:
            ok = self.lib.sim_cmd(self.h, name.encode(), float(arg), why, 128)
        return bool(ok), why.value.decode()

    def status(self):
        buf = ctypes.create_string_buffer(16384)
        with self.lock:
            self.lib.sim_status(self.h, buf, 16384)
        s = json.loads(buf.value.decode())
        s["sim"] = True; s["speed"] = self.speed; s["alpaca_connected"] = self.connected
        return s


# ---------------------------------------------------------------- Alpaca
SHUTTER_CODE = {"open": 0, "closed": 1, "opening": 2, "closing": 3, "error": 4, "stopped": 4}
DESCRIPTION = "IUB CORE 2.3 m dome (CASSA, IUB)"
ERR_NOT_IMPLEMENTED, ERR_INVALID_VALUE, ERR_NOT_CONNECTED, ERR_INVALID_OP = 0x400, 0x401, 0x407, 0x40B
CAN = {"canfindhome": True, "canpark": True, "cansetaltitude": False, "cansetazimuth": True, "cansetpark": True,
       "cansetshutter": True, "canslave": False, "cansyncazimuth": True}


def alpaca_get(dome, member):
    s = dome.status()
    if member in CAN: return CAN[member]
    return {
        "connected": dome.connected, "description": DESCRIPTION, "driverinfo": "IUB CORE dome firmware (simulator)",
        "driverversion": "1.0", "interfaceversion": 2, "name": "IUB CORE dome", "supportedactions": [],
        "azimuth": round(s["azimuth"], 3), "athome": s["at_home"], "atpark": s["at_park"],
        "shutterstatus": SHUTTER_CODE.get(s["shutter"], 4), "slewing": s["slewing"] or s["shutter"] in ("opening", "closing"),
        "slaved": False, "altitude": 90.0 if s["shutter"] == "open" else 0.0,
    }.get(member, KeyError)


def alpaca_put(dome, member, form):
    if member == "connected":
        dome.connected = form.get("Connected", "false").lower() == "true"; return True, ""
    if not dome.connected: return False, (ERR_NOT_CONNECTED, "not connected")
    m = {"abortslew": ("abort", 0), "closeshutter": ("close", 0), "openshutter": ("open", 0), "findhome": ("home", 0),
         "park": ("park", 0), "setpark": ("setpark", 0)}
    if member in m:
        ok, why = dome.cmd(*m[member]); return ok, ("" if ok else (ERR_INVALID_OP, why))
    if member in ("slewtoazimuth", "synctoazimuth"):
        try: az = float(form.get("Azimuth", ""))
        except ValueError: return False, (ERR_INVALID_VALUE, "Azimuth missing")
        if not 0 <= az < 360: return False, (ERR_INVALID_VALUE, "Azimuth must be 0 to 360")
        ok, why = dome.cmd("slew" if member == "slewtoazimuth" else "sync", az)
        return ok, ("" if ok else (ERR_INVALID_OP, why))
    if member in ("slewtoaltitude", "slavedd", "slaved"): return False, (ERR_NOT_IMPLEMENTED, "not implemented")
    return False, (ERR_NOT_IMPLEMENTED, "unknown member")


class Handler(BaseHTTPRequestHandler):
    server_version = "IUBCOREDome/1.0"
    stid = 0

    def log_message(self, *a): pass

    def _send(self, code, body, ctype="application/json"):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(b)

    def _alpaca(self, value=None, err=None, ctid=0):
        Handler.stid += 1
        r = {"ClientTransactionID": ctid, "ServerTransactionID": Handler.stid, "ErrorNumber": 0, "ErrorMessage": ""}
        if err: r["ErrorNumber"], r["ErrorMessage"] = err
        if value is not None: r["Value"] = value
        self._send(200, json.dumps(r))

    def do_GET(self):
        u = urlparse(self.path); q = {k.lower(): v[0] for k, v in parse_qs(u.query).items()}
        ctid = int(q.get("clienttransactionid", 0) or 0)
        dome = self.server.dome
        if u.path in ("/", "/index.html"):
            return self._send(200, open(UI, "rb").read(), "text/html; charset=utf-8")
        if u.path == "/api/status": return self._send(200, json.dumps(dome.status()))
        if u.path == "/management/apiversions": return self._alpaca([1], ctid=ctid)
        if u.path == "/management/v1/description":
            return self._alpaca({"ServerName": "IUB CORE dome", "Manufacturer": "CASSA, IUB", "ManufacturerVersion": "1.0", "Location": "Dhaka"}, ctid=ctid)
        if u.path == "/management/v1/configureddevices":
            return self._alpaca([{"DeviceName": "IUB CORE dome", "DeviceType": "Dome", "DeviceNumber": 0, "UniqueID": "iub-core-dome-0"}], ctid=ctid)
        if u.path.startswith("/api/v1/dome/0/"):
            v = alpaca_get(dome, u.path.rsplit("/", 1)[1].lower())
            if v is KeyError: return self._alpaca(err=(ERR_NOT_IMPLEMENTED, "unknown member"), ctid=ctid)
            return self._alpaca(v, ctid=ctid)
        self._send(404, '{"error":"not found"}')

    def do_PUT(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length", 0) or 0)
        form = {k: v[0] for k, v in parse_qs(self.rfile.read(n).decode()).items()}
        ctid = int(form.get("ClientTransactionID", 0) or 0)
        if u.path.startswith("/api/v1/dome/0/"):
            ok, err = alpaca_put(self.server.dome, u.path.rsplit("/", 1)[1].lower(), form)
            return self._alpaca(err=None if ok else err, ctid=ctid)
        self._send(404, '{"error":"not found"}')

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/api/cmd":
            n = int(self.headers.get("Content-Length", 0) or 0)
            try: body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError: return self._send(400, '{"ok":false,"why":"bad json"}')
            name = str(body.get("name", "")); arg = float(body.get("arg", 0) or 0)
            if name == "speed": self.server.dome.speed = max(0.1, min(50.0, arg)); return self._send(200, '{"ok":true}')
            ok, why = self.server.dome.cmd(name, arg)
            return self._send(200, json.dumps({"ok": ok, "why": why}))
        self._send(404, '{"error":"not found"}')


def discovery(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try: s.bind(("", 32227))
    except OSError: return
    while True:
        data, addr = s.recvfrom(64)
        if data.startswith(b"alpacadiscovery1"): s.sendto(json.dumps({"AlpacaPort": port}).encode(), addr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=11111)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--lib", default=os.path.join(HERE, "libdomesim.so"))
    a = ap.parse_args()
    srv = ThreadingHTTPServer(("", a.port), Handler); srv.dome = Dome(a.lib, a.speed)
    threading.Thread(target=discovery, args=(a.port,), daemon=True).start()
    print(f"IUB CORE dome simulator on http://localhost:{a.port}  (Alpaca device: Dome 0)")
    srv.serve_forever()


if __name__ == "__main__":
    main()
