"""IUB CORE observatory service: sky, telescope, dome slaving and true-north calibration.

Pure Python (standard library only), so it can move into CRITO's backend unchanged.

Geometry (from the rev C model):
  * The pier stands on the dome centre; the EQ8-R's two axes cross 238 mm north of the dome sphere's centre, at its height.
  * The tube's optical axis is 416.25 mm from that point, along the declination axis.  So the slit must be over the point
    where the *offset* tube axis meets the dome, not over the telescope's own azimuth.  The difference is up to ~21 deg.
  * Dome sphere radius 1150 mm; slit 628 mm wide (flanges at +-314 mm); fully open it runs from 5.1 deg above the
    horizon on the slit side to 19.4 deg past the zenith.  Aperture 356 mm (EdgeHD 14).
Azimuths are true (from true north, clockwise).  Angles in degrees unless named _rad.
"""
import math, time

D2R = math.pi / 180.0

SITE = {"name": "IUB, Bashundhara, Dhaka", "lat": 23.8151, "lon": 90.4255, "elev_m": 60.0}
GEOM = {
    "R": 1.150,              # dome sphere radius (m)
    "tube_off": 0.41625,     # tube axis to RA/Dec axis crossing, along the Dec axis (m)
    "axes_north": 0.23789,   # the axes cross this far north of the dome centre, at the dome centre's height (m)
    "ap_r": 0.178,           # aperture radius (m)
    "slit_hw": 0.314,        # half the slit width (m)
    "low": (-1.4812085762900278, -0.5116956300996975),   # lower panel, closed (rad along the slit, 0 = zenith)
    "upp": (-0.5717000497832626, 0.6230825429619757),    # upper panel, closed
    "sky_end": 0.33780847672350256,                      # far end of the opening
    "travel": 104.22,        # lower-panel travel (deg); the upper panel moves half as far
}

# bright stars, J2000 (RA hours, Dec deg): enough to pick 3-4 calibration stars spread round the sky on any night
STARS = {
    "Sirius": (6.7525, -16.716), "Canopus": (6.3992, -52.696), "Arcturus": (14.2610, 19.182), "Vega": (18.6156, 38.784),
    "Capella": (5.2782, 45.998), "Rigel": (5.2423, -8.202), "Procyon": (7.6550, 5.225), "Betelgeuse": (5.9195, 7.407),
    "Achernar": (1.6286, -57.237), "Altair": (19.8464, 8.868), "Aldebaran": (4.5987, 16.509), "Antares": (16.4901, -26.432),
    "Spica": (13.4199, -11.161), "Pollux": (7.7553, 28.026), "Fomalhaut": (22.9608, -29.622), "Deneb": (20.6905, 45.280),
    "Regulus": (10.1395, 11.967), "Castor": (7.5767, 31.888), "Polaris": (2.5302, 89.264), "Alphard": (9.4598, -8.659),
    "Hamal": (2.1196, 23.462), "Diphda": (0.7265, -17.987), "Mirfak": (3.4054, 49.861), "Alpheratz": (0.1398, 29.091),
    "Dubhe": (11.0621, 61.751), "Alkaid": (13.7923, 49.313), "Rasalhague": (17.5822, 12.560), "Enif": (21.7364, 9.875),
}


def wrap360(a): return a % 360.0
def wrap180(a): return (a + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------ time and sky
def jd(unix): return unix / 86400.0 + 2440587.5


def lst_deg(unix, lon=None):
    n = jd(unix) - 2451545.0
    return wrap360(280.46061837 + 360.98564736629 * n + (SITE["lon"] if lon is None else lon))


def sun_radec(unix):
    """Low-precision solar position (Astronomical Almanac): about 0.01 deg, plenty for a shadow sighting."""
    n = jd(unix) - 2451545.0
    L = wrap360(280.460 + 0.9856474 * n); g = wrap360(357.528 + 0.9856003 * n) * D2R
    lam = (L + 1.915 * math.sin(g) + 0.020 * math.sin(2 * g)) * D2R
    eps = (23.439 - 0.0000004 * n) * D2R
    ra = math.atan2(math.cos(eps) * math.sin(lam), math.cos(lam)) / D2R
    dec = math.asin(math.sin(eps) * math.sin(lam)) / D2R
    return wrap360(ra), dec


def altaz(ha, dec, lat=None):
    lat = (SITE["lat"] if lat is None else lat) * D2R; h = ha * D2R; d = dec * D2R
    sa = math.sin(d) * math.sin(lat) + math.cos(d) * math.cos(lat) * math.cos(h)
    alt = math.asin(max(-1, min(1, sa)))
    az = math.atan2(-math.cos(d) * math.sin(h), math.sin(d) * math.cos(lat) - math.cos(d) * math.sin(lat) * math.cos(h))
    return alt / D2R, wrap360(az / D2R)


def sun_altaz(unix):
    ra, dec = sun_radec(unix); return altaz(wrap180(lst_deg(unix) - ra), dec)


def bearing(lat1, lon1, lat2, lon2):
    """Initial great-circle bearing and distance (m) from point 1 to point 2."""
    p1, p2, dl = lat1 * D2R, lat2 * D2R, (lon2 - lon1) * D2R
    y = math.sin(dl) * math.cos(p2); x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return wrap360(math.atan2(y, x) / D2R), 2 * 6371008.8 * math.asin(math.sqrt(a))


# ------------------------------------------------------------------ vectors (east, north, up)
def vec(alt, az):
    a, z = alt * D2R, az * D2R; return (math.cos(a) * math.sin(z), math.cos(a) * math.cos(z), math.sin(a))
def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def mul(a, k): return (a[0] * k, a[1] * k, a[2] * k)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def unit(a): n = math.sqrt(dot(a, a)); return mul(a, 1.0 / n) if n > 1e-12 else (0.0, 0.0, 0.0)
def pole(): lat = SITE["lat"] * D2R; return (0.0, math.cos(lat), math.sin(lat))


def normal_side(ha):
    """ASCOM SideOfPier for the counterweight-down pointing: pierEast (0) looking west (HA > 0), pierWest (1) looking east."""
    return 0 if wrap180(ha) >= 0 else 1


def tube_origin(p, side):
    """Point on the tube axis nearest the axes crossing: offset along the Dec axis, on the side the pier side puts it."""
    s = 1.0 if side == 0 else -1.0
    return add((0.0, GEOM["axes_north"], 0.0), mul(unit(cross(pole(), p)), s * GEOM["tube_off"]))


def hit_sphere(o, d, R=None):
    R = GEOM["R"] if R is None else R
    b = dot(o, d); c = dot(o, o) - R * R; disc = b * b - c
    return None if disc < 0 else add(o, mul(d, -b + math.sqrt(disc)))


def az_of(pt): return wrap360(math.atan2(pt[0], pt[1]) / D2R)


def need_az(ha, dec, side):
    """True slit azimuth that centres the slit on the (offset) tube axis."""
    alt, az = altaz(ha, dec); p = vec(alt, az)
    pt = hit_sphere(tube_origin(p, side), p)
    return az_of(pt) if pt else az


def slit_coords(pt, dome_az):
    a = dome_az * D2R
    along = pt[0] * math.sin(a) + pt[1] * math.cos(a); across = pt[0] * math.cos(a) - pt[1] * math.sin(a)
    return across, math.atan2(-along, pt[2])          # across (m), u (rad): -90 deg = slit-side horizon, 0 = zenith


def blocked(pt, dome_az, lower_deg):
    """Why a point on the dome is not open sky, or '' if it is."""
    x, u = slit_coords(pt, dome_az)
    if abs(x) > GEOM["slit_hw"]: return "slit side"
    if u < GEOM["low"][0]: return "sill"
    if u > GEOM["sky_end"]: return "dome behind the zenith"
    la = lower_deg * D2R; ua = la / 2
    if GEOM["low"][0] + la < u < GEOM["low"][1] + la: return "lower shutter"
    if GEOM["upp"][0] + ua < u < GEOM["upp"][1] + ua: return "upper shutter"
    return ""


def beam(ha, dec, side, dome_az, lower_deg, n_ring=(6, 12)):
    """Fraction of the 356 mm aperture's beam that leaves the dome unobstructed, and what blocks the rest."""
    alt, az = altaz(ha, dec); p = vec(alt, az); o = tube_origin(p, side)
    up = (0.0, 0.0, 1.0) if abs(p[2]) < 0.95 else (1.0, 0.0, 0.0)
    e1 = unit(cross(up, p)); e2 = cross(p, e1)
    pts = [(0.0, 0.0)]
    for k, n in enumerate(n_ring):
        r = GEOM["ap_r"] * (k + 1) / len(n_ring)
        pts += [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    ok = 0; why = {}
    for a, b in pts:
        q = add(o, add(mul(e1, a), mul(e2, b))); h = hit_sphere(q, p)
        r = blocked(h, dome_az, lower_deg) if h else "?"
        if r: why[r] = why.get(r, 0) + 1
        else: ok += 1
    worst = max(why, key=why.get) if why else ""
    return {"clear": ok / len(pts), "blocked_by": worst, "alt": alt, "az": az}


def edge_az(ha, dec, side, sign, thresh=0.97, lower_deg=None):
    """True dome azimuth, on the `sign` side of the beam centre, where the slit's side first cuts into the beam.
    None if turning 25 deg does not clip it (near the zenith the slit is wide open in azimuth)."""
    lower = GEOM["travel"] if lower_deg is None else lower_deg; n = need_az(ha, dec, side)
    clipped = lambda a: beam(ha, dec, side, wrap360(n + sign * a), lower, (3, 6))["clear"] < thresh
    if clipped(0): return None
    a = 0.0
    while a < 25 and not clipped(a + 0.5): a += 0.5
    if a >= 25: return None
    lo, hi = a, a + 0.5
    while hi - lo > 0.005:
        mid = (lo + hi) / 2
        if clipped(mid): hi = mid
        else: lo = mid
    return wrap360(n + sign * (lo + hi) / 2)


# ------------------------------------------------------------------ simulated mount (EQ8-R on the wedge)
class SimMount:
    RATE = 3.7               # deg/s on each axis
    FLIP_PAST = 5.0          # deg of hour angle past the meridian before a counterweight-up mount flips

    def __init__(self):
        self.ha, self.dec, self.side = 0.0, 90.0 - 0.01, 1     # parked at the pole
        self.ra = None; self.tracking = False; self.slewing = False; self.target = None; self.name = "EQ8-R (simulator)"
        self.flipping = False; self.connected = True; self.last = None; self.msg = ""

    def radec(self, lst): return wrap360(lst - self.ha), self.dec

    def goto(self, ra, dec, lst):
        ha = wrap180(lst - ra); alt, _ = altaz(ha, dec)
        if alt < 10: self.msg = f"refused: target {alt:.0f} deg up (limit 10 deg)"; return False
        self.target = (ra, dec); self.side_target = normal_side(ha); self.slewing = True; self.tracking = True; self.msg = ""
        return True

    def stop(self): self.slewing = False; self.target = None; self.flipping = False

    def step(self, dt, lst):
        if self.slewing and self.target:
            ra, dec = self.target; tha = wrap180(lst - ra)
            dh = wrap180(tha - self.ha); dd = dec - self.dec; m = self.RATE * dt
            self.ha = wrap180(self.ha + max(-m, min(m, dh))); self.dec += max(-m, min(m, dd))
            rh, rd = wrap180(tha - self.ha), dec - self.dec
            if abs(rh) < 0.5 and abs(rd) < 0.5: self.side = self.side_target
            if abs(rh) < 1e-3 and abs(rd) < 1e-3: self.slewing = False; self.flipping = False; self.ra = ra
        elif self.tracking:
            self.ha = wrap180(self.ha + 15.041 / 3600 * dt)
            if self.side == 1 and self.ha > self.FLIP_PAST:                    # meridian flip
                self.target = (wrap360(lst - self.ha), self.dec); self.side_target = 0; self.slewing = True; self.flipping = True
            if altaz(self.ha, self.dec)[0] < 5: self.tracking = False; self.msg = "tracking stopped: below 5 deg"


class AlpacaMount:
    """A real mount through ASCOM Alpaca (what CRITO would use): read-only here, for slaving and calibration."""
    def __init__(self, base, n=0):
        self.base = base.rstrip("/"); self.n = n; self.name = f"Alpaca telescope {n} at {base}"; self.msg = ""
        self.ha = 0.0; self.dec = 0.0; self.side = 0; self.tracking = False; self.slewing = False; self.flipping = False; self.connected = False

    def _get(self, m):
        import json, urllib.request
        with urllib.request.urlopen(f"{self.base}/api/v1/telescope/{self.n}/{m}?ClientID=7", timeout=2) as r:
            j = json.load(r)
        if j.get("ErrorNumber"): raise RuntimeError(j.get("ErrorMessage"))
        return j.get("Value")

    def step(self, dt, lst):
        try:
            ra = float(self._get("rightascension")) * 15.0; self.dec = float(self._get("declination"))
            self.side = int(self._get("sideofpier")); self.tracking = bool(self._get("tracking")); self.slewing = bool(self._get("slewing"))
            self.ha = wrap180(lst - ra); self.connected = True; self.msg = ""
        except Exception as e:                                              # noqa: BLE001 (any failure = not connected)
            self.connected = False; self.msg = f"no answer: {e}"

    def radec(self, lst): return wrap360(lst - self.ha), self.dec
    def goto(self, ra, dec, lst): self.msg = "goto from here is off for a real mount: use CRITO"; return False
    def stop(self): pass


# ------------------------------------------------------------------ slaving
class Slaver:
    def __init__(self):
        self.enabled = False; self.deadband = 2.0; self.lead = 120.0; self.target = None; self.last_cmd = None; self.note = ""

    def choose(self, mount, lst):
        """Slit azimuth to go to: centred between now and `lead` seconds ahead, unless the sky is turning too fast."""
        now = need_az(mount.ha, mount.dec, mount.side)
        later = need_az(wrap180(mount.ha + 15.041 / 3600 * self.lead), mount.dec, mount.side)
        d = wrap180(later - now)
        return (now, wrap360(now + d / 2)) if abs(d) < 8 else (now, now)


# ------------------------------------------------------------------ true north
METHODS = {
    "star_edges": ("Star, slit edges", 0.05, "Telescope on a plate-solved star, taking short exposures. Turn the dome until the star just starts "
                   "to dim, mark; turn back past it to the other edge, mark. The service knows where each edge should cut the beam."),
    "star_eye": ("Star, centred by eye", 0.5, "Telescope on a plate-solved star; stand under the tube and centre the slit on it by eye."),
    "sun": ("Sun, slit shadow", 0.2, "Daytime, sun 5-70 deg up. Turn the slit toward the sun until its patch of sunlight falls evenly on "
            "both sides of the pier (or a plumb line). Never look at the sun or point the telescope at it."),
    "landmark": ("Surveyed landmark", None, "A distant landmark of known position (GNSS or survey): centre the slit on it. "
                 "Accuracy depends on distance: 5 km gives about 0.1 deg if the dome's own position is known to 10 m."),
}


def fit_offsets(obs):
    """North correction = weighted mean of the sightings' offsets (true minus dome reading).
    With 6 or more sightings spread round the dome it also fits c0 + c1 sin A + c2 cos A, only as a check: a real sin/cos term
    means the telescope is not at the dome's centre (or the strip map is wrong), which a single north correction cannot fix."""
    if not obs: return None
    ref = obs[0]["offset"]; ys = [ref + wrap180(o["offset"] - ref) for o in obs]; ws = [1.0 / max(o["sigma"], 0.02) ** 2 for o in obs]
    W = sum(ws); c0 = sum(w * y for w, y in zip(ws, ys)) / W
    res = [wrap180(y - c0) for y in ys]
    out = {"n": len(obs), "c0": wrap180(c0), "sigma": math.sqrt(1.0 / W), "rms": math.sqrt(sum(r * r for r in res) / len(res)), "residuals": res, "ecc": None}
    azs = [o["dome_az"] for o in obs]
    span = max(abs(wrap180(a - b)) for a in azs for b in azs)
    if len(obs) >= 6 and span > 120:
        X = [(1.0, math.sin(a * D2R), math.cos(a * D2R)) for a in azs]
        A = [[sum(w * x[i] * x[j] for w, x in zip(ws, X)) for j in range(3)] for i in range(3)]
        b = [sum(w * x[i] * y for w, x, y in zip(ws, X, ys)) for i in range(3)]
        sol = _solve3(A, b)
        if sol: out["ecc"] = math.hypot(sol[1], sol[2]) * D2R * GEOM["R"] * 1000.0      # mm of apparent centre offset
    return out


def _solve3(A, b):
    m = [row[:] + [bb] for row, bb in zip(A, b)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(m[r][i]))
        if abs(m[p][i]) < 1e-12: return None
        m[i], m[p] = m[p], m[i]
        for r in range(3):
            if r != i:
                f = m[r][i] / m[i][i]; m[r] = [x - f * y for x, y in zip(m[r], m[i])]
    return [m[i][3] / m[i][i] for i in range(3)]


def now(): return time.time()
