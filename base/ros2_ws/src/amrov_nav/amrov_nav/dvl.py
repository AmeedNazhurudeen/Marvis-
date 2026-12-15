"""Water Linked DVL A50/A125 protocol (newline-delimited JSON on TCP 16171), as used by the official BlueOS extension."""
import json
import math

PORT = 16171
FOM_MAX = 0.4


def parse_lines(buffer):
    """Split a TCP receive buffer into complete JSON reports. Returns (reports, remainder)."""
    *lines, rest = buffer.split("\n")
    out = []
    for line in lines:
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if isinstance(d, dict) and "type" in d:
            out.append(d)
    return out, rest


def velocity_report(d):
    """Returns dict(vx, vy, vz [m/s, DVL frame FRD], dt [s], altitude, valid, confidence 0-100) or None."""
    if d.get("type") != "velocity":
        return None
    try:
        valid = bool(d["velocity_valid"])
        fom = float(d.get("fom", FOM_MAX))
        altitude = float(d.get("altitude", -1))                              # infinite / not a number = no bottom seen
        altitude = altitude if math.isfinite(altitude) and 0.0 <= altitude < 100.0 else -1.0
        return dict(vx=float(d["vx"]), vy=float(d["vy"]), vz=float(d["vz"]), dt=float(d["time"]) / 1000.0, altitude=altitude,
                    valid=valid, confidence=100.0 * (1 - min(FOM_MAX, fom) / FOM_MAX) if valid else 0.0)
    except (KeyError, TypeError, ValueError):
        return None


def position_delta(v, mount_yaw_deg=0.0):
    """Body-frame (FRD) position change over the report interval, correcting a DVL rotated about the vertical axis."""
    a = math.radians(mount_yaw_deg)
    return (v["dt"] * (math.cos(a) * v["vx"] - math.sin(a) * v["vy"]), v["dt"] * (math.sin(a) * v["vx"] + math.cos(a) * v["vy"]), v["dt"] * v["vz"])
