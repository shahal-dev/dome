#!/usr/bin/env python3
"""IUB CORE dome service: the dome console, telescope slaving and true-north calibration.

Talks to the dome either as a simulator (the real control code, core/dome_core.cpp, compiled into libdomesim and run
against a model of the dome) or to the real wall controller over the network.  Telescope: a simulated EQ8-R, or any
ASCOM Alpaca telescope (what CRITO drives).

  /                         the dome console (ui/console.html)
  /controller               the wall controller's own small screen (ui/index.html, also served by the ESP32)
  /api/status               dome status JSON          /api/cmd    POST {"name", "arg"}: dome commands
  /api/obs                  observatory JSON (sky, mount, slaving, calibration)     /api/obs/cmd  POST {"name", ...}
  /api/v1/dome/0/...        ASCOM Alpaca Dome (slaving included)    /api/v1/telescope/0/...  Alpaca telescope (simulator)
  /management/...           Alpaca management API;  UDP 32227 answers Alpaca discovery

Standard library only.  Build the simulator first (make -C software sim), then:
    python3 software/sim/server.py                       simulator, http://localhost:11111
    python3 software/sim/server.py --speed 10            time 10x faster
    python3 software/sim/server.py --dome http://dome-wall.local --telescope http://crito-pc:11112/0
"""
import argparse, ctypes, json, math, os, random, socket, sys, threading, time, urllib.parse, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sky  # noqa: E402

UI_DIR = os.path.join(HERE, "..", "ui")


# ================================================================== dome backends
class SimDome:
    sim = True

    def __init__(self, lib_path, speed=1.0, as_built=True):
        self.lib = ctypes.CDLL(lib_path)
        self.lib.sim_new.restype = ctypes.c_void_p
        self.lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_int]
        self.lib.sim_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double, ctypes.c_char_p, ctypes.c_int]
        self.lib.sim_status.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self.h = self.lib.sim_new(); self.lock = threading.Lock(); self.speed = speed; self.connected = False
        if as_built: self.cmd("as_built")
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last = time.monotonic()
        while True:
            time.sleep(0.02)
            now = time.monotonic(); dt = (now - last) * self.speed; last = now
            n = max(1, int(round(dt / 0.01)))
            with self.lock: self.lib.sim_step(self.h, dt / n, n)

    def cmd(self, name, arg=0.0):
        why = ctypes.create_string_buffer(128)
        with self.lock: ok = self.lib.sim_cmd(self.h, name.encode(), float(arg), why, 128)
        return bool(ok), why.value.decode()

    def status(self):
        buf = ctypes.create_string_buffer(32768)
        with self.lock: self.lib.sim_status(self.h, buf, 32768)
        s = json.loads(buf.value.decode()); s["sim"] = True; s["speed"] = self.speed; s["alpaca_connected"] = self.connected
        return s


class RealDome:
    """The wall controller over the network: its /api/status, and ASCOM Alpaca (with iub: actions) for commands."""
    sim = False
    ALPACA = {"slew": "slewtoazimuth", "sync": "synctoazimuth", "abort": "abortslew", "home": "findhome", "park": "park",
              "setpark": "setpark", "open": "openshutter", "close": "closeshutter"}
    ACTIONS = {"train": "iub:train", "learn_park": "iub:learnpark", "clear_alarm": "iub:clearalarm"}

    def __init__(self, base):
        self.base = base.rstrip("/"); self.speed = 1.0; self.connected = False; self.ctid = 0; self.last = None
        try: self._put("connected", {"Connected": "true"})
        except Exception: pass  # noqa: BLE001

    def _put(self, member, form):
        self.ctid += 1; form = {"ClientID": 7, "ClientTransactionID": self.ctid, **form}
        req = urllib.request.Request(f"{self.base}/api/v1/dome/0/{member}", data=urllib.parse.urlencode(form).encode(), method="PUT")
        with urllib.request.urlopen(req, timeout=3) as r: j = json.load(r)
        return j.get("ErrorNumber", 0) == 0, j.get("ErrorMessage", "")

    def cmd(self, name, arg=0.0):
        try:
            if name in self.ALPACA:
                form = {"Azimuth": f"{arg:.3f}"} if name in ("slew", "sync") else {}
                return self._put(self.ALPACA[name], form)
            if name in self.ACTIONS: return self._put("action", {"Action": self.ACTIONS[name], "Parameters": ""})
            return False, "simulator only"
        except Exception as e:  # noqa: BLE001
            return False, f"no answer from the wall controller: {e}"

    def status(self):
        try:
            with urllib.request.urlopen(f"{self.base}/api/status", timeout=2) as r: s = json.load(r)
            s["sim"] = False; s["speed"] = 1.0; self.last = s; return s
        except Exception as e:  # noqa: BLE001
            return {"offline": True, "why": str(e), "sim": False, "azimuth": 0, "az_known": False, "log": [], "t": 0}


# ================================================================== observatory (sky clock, mount, slaving, calibration)
class Observatory:
    def __init__(self, dome, mount):
        self.dome = dome; self.mount = mount; self.slave = sky.Slaver(); self.lock = threading.Lock()
        self.obs = []; self.applied = []; self.edge = None; self.drift = []; self.msg = ""; self.last_idx_t = None
        self.sky_base = time.time(); self.dome_t0 = None; self.op_busy = False; self.last_sky = None; self.status = {}

    # ---- clocks: the simulator's sky runs on the simulator's clock (so 10x speed is 10x for the stars too)
    def sky_time(self, s):
        if not self.dome.sim: return time.time()
        if self.dome_t0 is None: self.dome_t0 = s.get("t", 0.0)
        return self.sky_base + (s.get("t", 0.0) - self.dome_t0)

    def set_sky_time(self, unix, s):
        self.sky_base = unix; self.dome_t0 = s.get("t", 0.0)

    def loop(self):
        while True:
            time.sleep(0.2)
            try: self.tick()
            except Exception as e:  # noqa: BLE001
                self.msg = f"service error: {e}"

    def tick(self):
        s = self.dome.status(); u = self.sky_time(s); lst = sky.lst_deg(u)
        dt = 0.0 if self.last_sky is None else max(0.0, u - self.last_sky); self.last_sky = u
        with self.lock:
            self.mount.step(dt, lst)
            # drift log: every index-strip pass the controller corrects
            ix = s.get("index") or {}
            if ix.get("last_t", -1) >= 0 and ix.get("last_t") != self.last_idx_t:
                self.last_idx_t = ix["last_t"]; self.drift.append({"t": u, "k": ix["last"], "err": ix["last_err"]}); self.drift = self.drift[-200:]
            self.slave_step(s, lst)
            self.status = s

    def slave_step(self, s, lst):
        sl = self.slave; m = self.mount
        if not sl.enabled: sl.note = ""; return
        if s.get("offline") or not getattr(m, "connected", True): sl.note = "waiting: no dome or no telescope"; return
        if not s.get("az_known"): sl.note = "waiting: dome azimuth unknown (find azimuth first)"; return
        if s.get("key") != "REMOTE": sl.note = "waiting: door key not at REMOTE"; return
        if s.get("az_state") in ("training", "learning park", "homing"): sl.note = "waiting: dome busy (" + s["az_state"] + ")"; return
        if m.slewing and getattr(m, "target", None):            # mount on its way: send the dome to where it will be needed
            ra, dec = m.target; ha = sky.wrap180(lst - ra); side = getattr(m, "side_target", sky.normal_side(ha))
            need = sky.need_az(ha, dec, side); tgt = need
        else:
            need, tgt = sl.choose(m, lst)
        sl.target = tgt; dome_az = s["azimuth"]
        err = sky.wrap180(need - dome_az)
        b = sky.beam(m.ha, m.dec, m.side, dome_az, s.get("shutter_pos", 0)) if not m.slewing else {"clear": 1}
        move = abs(err) > sl.deadband or (b["clear"] < 0.98 and s.get("shutter") == "open")
        if s.get("slewing"):
            if sl.last_cmd is not None and abs(sky.wrap180(tgt - sl.last_cmd)) > 3: self.dome.cmd("slew", tgt); sl.last_cmd = tgt
            sl.note = "following"; return
        if move:
            ok, why = self.dome.cmd("slew", tgt); sl.last_cmd = tgt
            sl.note = "moving to " + f"{tgt:.1f}" if ok else "refused: " + why
        else: sl.note = f"in deadband (error {err:+.1f} deg)"

    # ---- snapshot for the console
    def snapshot(self):
        with self.lock:
            s = self.status; u = self.sky_time(s) if s else time.time(); lst = sky.lst_deg(u); m = self.mount
            ra, dec = m.radec(lst); alt, az = sky.altaz(m.ha, m.dec)
            need = sky.need_az(m.ha, m.dec, m.side)
            dome_az = s.get("azimuth", 0.0); shut = s.get("shutter_pos", 0.0)
            b = sky.beam(m.ha, m.dec, m.side, dome_az, shut)
            sun_alt, sun_az = sky.sun_altaz(u)
            out = {
                "utc": u, "lst": lst, "site": sky.SITE, "geom": sky.GEOM, "sun": {"alt": sun_alt, "az": sun_az},
                "mount": {"name": m.name, "connected": getattr(m, "connected", True), "ra": ra, "dec": dec, "ha": m.ha, "alt": alt, "az": az,
                          "side": m.side, "tracking": m.tracking, "slewing": m.slewing, "flipping": getattr(m, "flipping", False),
                          "target": getattr(m, "target", None), "msg": m.msg, "sim": isinstance(m, sky.SimMount)},
                "need": need, "need_minus_scope": sky.wrap180(need - az),
                "slave": {"enabled": self.slave.enabled, "deadband": self.slave.deadband, "lead": self.slave.lead,
                          "target": self.slave.target, "note": self.slave.note, "error": sky.wrap180(need - dome_az)},
                "beam": b,
                "calib": {"obs": self.obs, "fit": sky.fit_offsets(self.obs), "applied": self.applied, "edge": self.edge,
                          "methods": {k: {"name": v[0], "sigma": v[1], "how": v[2]} for k, v in sky.METHODS.items()}},
                "drift": self.drift[-60:], "msg": self.msg, "operator_busy": self.op_busy,
                "stars": self.stars(u, lst),
            }
            if s.get("sim"):        # truth, only the simulator knows it
                t = s.get("true_az", dome_az)
                out["truth"] = {"dome_az": t, "north_error": sky.wrap180(t - dome_az), "beam": sky.beam(m.ha, m.dec, m.side, t, shut)}
            return out

    def stars(self, u, lst):
        rows = []
        for n, (rah, dec) in sky.STARS.items():
            ha = sky.wrap180(lst - rah * 15); alt, az = sky.altaz(ha, dec)
            rows.append({"name": n, "ra": rah * 15, "dec": dec, "alt": round(alt, 1), "az": round(az, 1)})
        rows.sort(key=lambda r: -r["alt"])
        # suggest one well-placed star per quadrant, 25-70 deg up (spreads the azimuths for the fit)
        pick = []
        for q in range(4):
            c = [r for r in rows if 25 <= r["alt"] <= 70 and q * 90 <= r["az"] < (q + 1) * 90]
            if c: pick.append(min(c, key=lambda r: abs(r["alt"] - 45))["name"])
        for r in rows: r["suggest"] = r["name"] in pick
        return rows

    # ---- commands
    def command(self, body):
        n = body.get("name"); s = self.status; u = self.sky_time(s); lst = sky.lst_deg(u); m = self.mount
        with self.lock:
            if n == "slave": self.slave.enabled = bool(body.get("on")); self.slave.last_cmd = None; return True, ""
            if n == "slave_cfg":
                self.slave.deadband = max(0.3, min(10.0, float(body.get("deadband", self.slave.deadband))))
                self.slave.lead = max(0.0, min(600.0, float(body.get("lead", self.slave.lead)))); return True, ""
            if n == "goto":
                if "star" in body: rah, dec = sky.STARS[body["star"]]; ra = rah * 15
                else: ra, dec = float(body["ra"]), float(body["dec"])
                ok = m.goto(ra, dec, lst); return ok, m.msg
            if n == "mount_stop": m.stop(); m.tracking = False; return True, ""
            if n == "track": m.tracking = bool(body.get("on")); return True, ""
            if n == "sky_time":
                if body.get("when") == "now": self.set_sky_time(time.time(), s)
                elif body.get("when") == "tonight":     # 21:00 Dhaka (UTC+6) today, or tomorrow if past
                    t = time.time(); day = math.floor((t + 6 * 3600) / 86400) * 86400 - 6 * 3600 + 21 * 3600
                    self.set_sky_time(day if day > t - 3600 * 3 else day + 86400, s)
                elif body.get("when") == "noon":
                    t = time.time(); day = math.floor((t + 6 * 3600) / 86400) * 86400 - 6 * 3600 + 12 * 3600 + 900
                    self.set_sky_time(day, s)
                return True, ""
            if n in ("calib_record", "calib_edge"): return self.record(body, s, u, lst)
            if n == "calib_delete":
                i = int(body.get("i", -1))
                if 0 <= i < len(self.obs): self.obs.pop(i)
                return True, ""
            if n == "calib_clear": self.obs = []; self.edge = None; return True, ""
            if n == "calib_apply":
                fit = sky.fit_offsets(self.obs)
                if not fit: return False, "no observations"
                if s.get("slewing") or abs(s.get("az_speed", 0)) > 0.02: return False, "wait until the dome has stopped"
                new = sky.wrap360(s["azimuth"] + fit["c0"]); ok, why = self.dome.cmd("sync", new)
                if ok:
                    self.applied.append({"t": u, "shift": fit["c0"], "n": fit["n"], "rms": fit["rms"]}); self.obs = []; self.edge = None
                return ok, why
            if n == "sim_operator": return self.sim_operator(body, s, u, lst)
        return False, "unknown command"

    def true_for(self, method, body, u, lst):
        m = self.mount
        if method.startswith("star"):
            if m.slewing or not m.tracking: return None, "the telescope must be tracking a star (not slewing)"
            return sky.need_az(m.ha, m.dec, m.side), ""
        if method == "sun":
            alt, az = sky.sun_altaz(u)
            if alt < 5: return None, f"the sun is {alt:.0f} deg up: too low (set the sky clock to daytime in the simulator)"
            if alt > 70: return None, "the sun is too high: its azimuth changes too fast; use the morning or afternoon"
            return az, ""
        if method == "landmark":
            if body.get("bearing") not in (None, ""): return float(body["bearing"]) % 360, ""
            try: b, _ = sky.bearing(sky.SITE["lat"], sky.SITE["lon"], float(body["lat"]), float(body["lon"])); return b, ""
            except (KeyError, ValueError): return None, "give the landmark's bearing or its latitude and longitude"
        return None, "unknown method"

    def record(self, body, s, u, lst):
        method = body.get("method", "star_eye")
        if not s.get("az_known"): return False, "the dome's azimuth is unknown: find azimuth first"
        if s.get("slewing"): return False, "wait until the dome has stopped"
        true, why = self.true_for(method, body, u, lst)
        if true is None: return False, why
        label = body.get("label") or {"sun": "Sun"}.get(method, "")
        if body.get("name") == "calib_edge":
            # Each edge is a sighting of its own: the geometry says at what true azimuth the slit side starts to cut the beam
            # (the two edges are NOT symmetric about the beam centre: up to ~1.5 deg apart, because the tube is off-centre).
            m = self.mount; sign = 1 if sky.wrap180(s["azimuth"] - true) > 0 else -1
            e = sky.edge_az(m.ha, m.dec, m.side, sign)
            if e is None: return False, "the slit does not clip the beam here: use a star 25-60 deg up"
            if self.edge is None:
                self.edge = {"a1": s["azimuth"], "e1": e, "sign": sign, "t": u}; return True, "first edge marked: now turn to the other edge"
            if sign == self.edge["sign"]: return False, "that is the same edge again: turn past the centre to the other edge"
            a1, e1, a2, e2 = self.edge["a1"], self.edge["e1"], s["azimuth"], e; self.edge = None
            dome_az = sky.wrap360(a1 + sky.wrap180(a2 - a1) / 2)
            off = (sky.wrap180(e1 - a1) + sky.wrap180(e2 - a2)) / 2
            true = sky.wrap360(dome_az + off); method = "star_edges"
        else: dome_az = s["azimuth"]
        sig = sky.METHODS[method][1]
        if method == "landmark":
            dist = None
            try: _, dist = sky.bearing(sky.SITE["lat"], sky.SITE["lon"], float(body["lat"]), float(body["lon"]))
            except (KeyError, ValueError): pass
            sig = max(0.05, (10.0 / dist / sky.D2R) if dist else 0.3)
        self.obs.append({"method": method, "t": u, "dome_az": dome_az, "true_az": true, "offset": sky.wrap180(true - dome_az), "sigma": sig, "label": label})
        return True, ""

    def sim_operator(self, body, s, u, lst):
        """Simulator only: a person centres the slit (on the star, on the sun's shadow, on the landmark), with a person's error."""
        if not s.get("sim"): return False, "simulator only"
        method = body.get("method"); true, why = self.true_for(method, body, u, lst)
        if true is None: return False, why
        m = self.mount
        if method == "star_edges":                                  # where the star starts to dim, by the true geometry
            sign = -1 if body.get("which", 1) == 1 else 1; e0 = random.gauss(0, 0.03)
            if sky.edge_az(m.ha, m.dec, m.side, sign, thresh=0.95) is None: return False, "the slit does not clip the beam here: use a star 25-60 deg up"
            goal = lambda: sky.wrap360(sky.edge_az(m.ha, m.dec, m.side, sign, thresh=0.95) + e0)
        else:
            e0 = random.gauss(0, {"star_eye": 0.4, "sun": 0.15, "landmark": 0.1}.get(method, 0.3))
            goal = lambda: sky.wrap360(self.true_for(method, body, self.sky_time(self.status), sky.lst_deg(self.sky_time(self.status)))[0] + e0)
        if self.dome.status().get("slewing") or self.op_busy: return False, "the dome is moving"
        threading.Thread(target=self._operator_turns, args=(goal,), daemon=True).start()
        return True, "turning the dome by hand..."

    def _operator_turns(self, goal):
        """Like a person at the hand buttons: move, look, nudge, until the slit is where they want it (as far as they can tell).
        The sky keeps turning while they work, so they keep looking."""
        self.op_busy = True
        try: self._turns(goal)
        finally: self.op_busy = False

    def _turns(self, goal):
        for _ in range(8):
            s = self.dome.status(); miss = sky.wrap180(goal() - s["true_az"])
            if abs(miss) < 0.04: return
            self.dome.cmd("slew", sky.wrap360(s["azimuth"] + miss)); time.sleep(0.3)
            t0 = time.time()
            while self.dome.status().get("slewing") and time.time() - t0 < 120: time.sleep(0.1)
            time.sleep(0.2)


# ================================================================== Alpaca
SHUTTER_CODE = {"open": 0, "closed": 1, "opening": 2, "closing": 3, "error": 4, "stopped": 4}
ERR_NOT_IMPLEMENTED, ERR_INVALID_VALUE, ERR_NOT_CONNECTED, ERR_INVALID_OP = 0x400, 0x401, 0x407, 0x40B
CAN = {"canfindhome": True, "canpark": True, "cansetaltitude": False, "cansetazimuth": True, "cansetpark": True,
       "cansetshutter": True, "canslave": True, "cansyncazimuth": True}


def dome_get(srv, member):
    s = srv.obs.status or srv.dome.status(); d = srv.dome
    if member in CAN: return CAN[member]
    return {"connected": d.connected, "description": "IUB CORE 2.3 m dome (CASSA, IUB)", "driverinfo": "IUB CORE dome service",
            "driverversion": "2.0", "interfaceversion": 2, "name": "IUB CORE dome",
            "supportedactions": ["iub:train", "iub:learnpark", "iub:clearalarm"],
            "azimuth": round(s.get("azimuth", 0), 3), "athome": s.get("at_home", False), "atpark": s.get("at_park", False),
            "shutterstatus": SHUTTER_CODE.get(s.get("shutter"), 4),
            "slewing": bool(s.get("slewing")) or s.get("shutter") in ("opening", "closing"),
            "slaved": srv.obs.slave.enabled, "altitude": 90.0 if s.get("shutter") == "open" else 0.0}.get(member, KeyError)


def dome_put(srv, member, form):
    d = srv.dome
    if member == "connected": d.connected = form.get("Connected", "false").lower() == "true"; return True, ""
    if not d.connected: return False, (ERR_NOT_CONNECTED, "not connected")
    m = {"abortslew": "abort", "closeshutter": "close", "openshutter": "open", "findhome": "home", "park": "park", "setpark": "setpark"}
    if member in m:
        if member == "abortslew": srv.obs.slave.enabled = False
        ok, why = d.cmd(m[member]); return ok, ("" if ok else (ERR_INVALID_OP, why))
    if member == "slaved":
        srv.obs.slave.enabled = form.get("Slaved", "false").lower() == "true"; return True, ""
    if member == "action":
        a = {"iub:train": "train", "iub:learnpark": "learn_park", "iub:clearalarm": "clear_alarm"}.get(form.get("Action", "").lower())
        if not a: return False, (0x40C, "unknown action")
        ok, why = d.cmd(a); return ok, ("" if ok else (ERR_INVALID_OP, why))
    if member in ("slewtoazimuth", "synctoazimuth"):
        try: az = float(form.get("Azimuth", ""))
        except ValueError: return False, (ERR_INVALID_VALUE, "Azimuth missing")
        if not 0 <= az < 360: return False, (ERR_INVALID_VALUE, "Azimuth must be 0 to 360")
        if srv.obs.slave.enabled: return False, (ERR_INVALID_OP, "dome is slaved to the telescope")
        ok, why = d.cmd("slew" if member == "slewtoazimuth" else "sync", az); return ok, ("" if ok else (ERR_INVALID_OP, why))
    return False, (ERR_NOT_IMPLEMENTED, "not implemented")


def scope_get(srv, member):
    m = srv.obs.mount; u = srv.obs.sky_time(srv.obs.status or {}); lst = sky.lst_deg(u); ra, dec = m.radec(lst); alt, az = sky.altaz(m.ha, m.dec)
    return {"connected": True, "name": "EQ8-R (simulator)", "description": "IUB CORE telescope simulator", "driverinfo": "IUB CORE dome service",
            "driverversion": "2.0", "interfaceversion": 3, "supportedactions": [], "rightascension": ra / 15, "declination": dec,
            "altitude": alt, "azimuth": az, "sideofpier": m.side, "siderealtime": lst / 15, "tracking": m.tracking, "slewing": m.slewing,
            "atpark": False, "athome": False, "canslew": True, "canslewasync": True, "cansettracking": True, "cansync": False,
            "canpark": False, "alignmentmode": 2, "equatorialsystem": 1, "sitelatitude": sky.SITE["lat"], "sitelongitude": sky.SITE["lon"],
            "utcdate": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(u)) + "Z"}.get(member, KeyError)


def scope_put(srv, member, form):
    m = srv.obs.mount; lst = sky.lst_deg(srv.obs.sky_time(srv.obs.status or {}))
    if member == "connected": return True, ""
    if member in ("slewtocoordinatesasync", "slewtocoordinates"):
        try: ra = float(form["RightAscension"]) * 15; dec = float(form["Declination"])
        except (KeyError, ValueError): return False, (ERR_INVALID_VALUE, "RightAscension and Declination needed")
        ok = m.goto(ra, dec, lst); return ok, ("" if ok else (ERR_INVALID_OP, m.msg))
    if member == "abortslew": m.stop(); return True, ""
    if member == "tracking": m.tracking = form.get("Tracking", "false").lower() == "true"; return True, ""
    return False, (ERR_NOT_IMPLEMENTED, "not implemented")


class Handler(BaseHTTPRequestHandler):
    server_version = "IUBCOREDome/2.0"; stid = 0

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

    def _file(self, name):
        try: return self._send(200, open(os.path.join(UI_DIR, name), "rb").read(), "text/html; charset=utf-8")
        except OSError: return self._send(404, "not found", "text/plain")

    def do_GET(self):
        u = urlparse(self.path); q = {k.lower(): v[0] for k, v in parse_qs(u.query).items()}
        ctid = int(q.get("clienttransactionid", 0) or 0); srv = self.server
        if u.path in ("/", "/index.html", "/console"): return self._file("console.html")
        if u.path == "/controller": return self._file("index.html")
        if u.path == "/api/status": return self._send(200, json.dumps(srv.obs.status or srv.dome.status()))
        if u.path == "/api/obs": return self._send(200, json.dumps(srv.obs.snapshot()))
        if u.path == "/management/apiversions": return self._alpaca([1], ctid=ctid)
        if u.path == "/management/v1/description":
            return self._alpaca({"ServerName": "IUB CORE dome service", "Manufacturer": "CASSA, IUB", "ManufacturerVersion": "2.0", "Location": "Dhaka"}, ctid=ctid)
        if u.path == "/management/v1/configureddevices":
            d = [{"DeviceName": "IUB CORE dome", "DeviceType": "Dome", "DeviceNumber": 0, "UniqueID": "iub-core-dome-0"}]
            if isinstance(srv.obs.mount, sky.SimMount): d.append({"DeviceName": "EQ8-R (simulator)", "DeviceType": "Telescope", "DeviceNumber": 0, "UniqueID": "iub-core-scope-sim-0"})
            return self._alpaca(d, ctid=ctid)
        for pre, fn in (("/api/v1/dome/0/", dome_get), ("/api/v1/telescope/0/", scope_get)):
            if u.path.startswith(pre):
                if pre.endswith("telescope/0/") and not isinstance(srv.obs.mount, sky.SimMount): break
                v = fn(srv, u.path.rsplit("/", 1)[1].lower())
                if v is KeyError: return self._alpaca(err=(ERR_NOT_IMPLEMENTED, "unknown member"), ctid=ctid)
                return self._alpaca(v, ctid=ctid)
        self._send(404, '{"error":"not found"}')

    def do_PUT(self):
        u = urlparse(self.path); n = int(self.headers.get("Content-Length", 0) or 0)
        form = {k: v[0] for k, v in parse_qs(self.rfile.read(n).decode()).items()}
        ctid = int(form.get("ClientTransactionID", 0) or 0)
        for pre, fn in (("/api/v1/dome/0/", dome_put), ("/api/v1/telescope/0/", scope_put)):
            if u.path.startswith(pre):
                ok, err = fn(self.server, u.path.rsplit("/", 1)[1].lower(), form)
                return self._alpaca(err=None if ok else err, ctid=ctid)
        self._send(404, '{"error":"not found"}')

    def do_POST(self):
        u = urlparse(self.path); n = int(self.headers.get("Content-Length", 0) or 0)
        try: body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError: return self._send(400, '{"ok":false,"why":"bad json"}')
        srv = self.server
        if u.path == "/api/cmd":
            name = str(body.get("name", "")); arg = float(body.get("arg", 0) or 0)
            if name == "speed":
                if not srv.dome.sim: return self._send(200, '{"ok":false,"why":"simulator only"}')
                srv.dome.speed = max(0.1, min(50.0, arg)); return self._send(200, '{"ok":true}')
            if name in ("slew", "sync") and srv.obs.slave.enabled: return self._send(200, json.dumps({"ok": False, "why": "dome is slaved to the telescope: turn slaving off first"}))
            if name == "abort": srv.obs.slave.enabled = False
            ok, why = srv.dome.cmd(name, arg); return self._send(200, json.dumps({"ok": ok, "why": why}))
        if u.path == "/api/obs/cmd":
            try: ok, why = srv.obs.command(body)
            except Exception as e:  # noqa: BLE001
                ok, why = False, str(e)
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
    ap.add_argument("--speed", type=float, default=1.0, help="simulator time factor")
    ap.add_argument("--dome", default="sim", help="'sim' or the wall controller's address, e.g. http://dome-wall.local")
    ap.add_argument("--telescope", default="sim", help="'sim' or an Alpaca telescope, e.g. http://192.168.1.20:11111/0")
    ap.add_argument("--ideal", action="store_true", help="simulator: a perfectly built dome (no north error, no chain stretch)")
    ap.add_argument("--lib", default=os.path.join(HERE, "libdomesim.so"))
    a = ap.parse_args()
    dome = SimDome(a.lib, a.speed, as_built=not a.ideal) if a.dome == "sim" else RealDome(a.dome)
    if a.telescope == "sim": mount = sky.SimMount()
    else:
        base, _, n = a.telescope.rstrip("/").rpartition("/")
        mount = sky.AlpacaMount(base, int(n)) if n.isdigit() else sky.AlpacaMount(a.telescope, 0)
    srv = ThreadingHTTPServer(("", a.port), Handler); srv.dome = dome; srv.obs = Observatory(dome, mount)
    threading.Thread(target=srv.obs.loop, daemon=True).start()
    threading.Thread(target=discovery, args=(a.port,), daemon=True).start()
    print(f"IUB CORE dome service on http://localhost:{a.port}   dome: {a.dome}   telescope: {a.telescope}")
    srv.serve_forever()


if __name__ == "__main__":
    main()
