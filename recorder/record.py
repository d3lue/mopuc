#!/usr/bin/env python3
"""MoPuc take recorder: logs every puc packet from the receiver with an arrival timestamp.

    ./record.sh                    record until Ctrl-C into takes/<date>_<time>/
    ./record.sh tinku_03           same, folder name ends in _tinku_03
    ./record.sh test --seconds 30  stop by itself after 30 s

For a live view with a record button, use ./monitor.sh instead (monitor.py); it uses the classes here.

Only one program can hold the receiver: close SlimeVR Server (and the monitor) before running this.

Output, per take:
    motion.csv   one row per motion packet (see COLUMNS)
    status.csv   one row per status packet: the receiver's own received/lost counters per puc
    take.json    start time, pucs seen, per-puc rate and gap summary

Time: `t` is seconds since the take started, from the computer's monotonic clock, stamped when the USB
report carrying the packet arrives. Packets that arrive in the same report share a timestamp. The pucs
do not send a clock or (over USB) a sequence number, so lost packets show up as gaps in `t`.

A puc only sends motion packets while it is moving. A puc at rest sends status packets only, so a gap in
motion.csv with no gap in status.csv means "held still", not "lost".

Orientation is the puc's own sensor-fusion quaternion (w, x, y, z) in the firmware's frame, before any of
the axis changes SlimeVR Server applies. Acceleration is in m/s^2 in the same frame, gravity removed by
the firmware.
"""
import argparse, csv, json, math, os, signal, struct, sys, time
from datetime import datetime

import hid

VID, PID = 0x1209, 0x7690
HERE = os.path.dirname(os.path.abspath(__file__))
TAKES = os.path.join(HERE, "takes")
COLUMNS = ["t", "puc", "id", "type", "qw", "qx", "qy", "qz", "ax", "ay", "az", "rssi_dbm", "batt_pct", "batt_v", "temp_c"]
STATUS_COLUMNS = ["t", "puc", "id", "received", "lost", "windows_hit", "windows_missed", "repeats", "max_gap", "rssi_dbm"]
GAP_S = 0.05  # a silence longer than this between motion packets counts as a gap in the summary


def load_names():
    try:
        return json.load(open(os.path.join(HERE, "pucs.json")))
    except FileNotFoundError:
        return {}


def quat_full(b):
    """Packet types 1 and 4: four signed 16-bit values, order x y z w, scale 1/32768."""
    x, y, z, w = struct.unpack_from("<4h", b, 2)
    return w / 32768, x / 32768, y / 32768, z / 32768


def quat_packed(b):
    """Packet types 2 and 7: 10+11+11 bit exponential map packed in 32 bits (firmware q_fem / q_iem)."""
    q = struct.unpack_from("<I", b, 5)[0]
    v = [(q & 1023) / 1024 * 2 - 1, ((q >> 10) & 2047) / 2048 * 2 - 1, ((q >> 21) & 2047) / 2048 * 2 - 1]
    d = v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
    inv = 1 / math.sqrt(d + 1e-9)
    a = (math.pi / 2) * d * inv
    k = math.sin(a) * inv
    return math.cos(a), k * v[0], k * v[1], k * v[2]


def accel(b, off):
    return [v / 128 for v in struct.unpack_from("<3h", b, off)]


def health(b):
    """Battery, temperature from bytes 2-4 (packet types 0 and 2)."""
    r = {}
    if b[2] & 0x80:
        r["batt_pct"] = b[2] & 0x7F
    if b[3]:
        r["batt_v"] = round((b[3] + 245) / 100, 2)
    if b[4]:
        r["temp_c"] = round((b[4] - 128.5) / 2 + 25, 1)
    return r


LOG_COMMAND, LOG_REPLY = 0x6B, 0x6C   # the on-board log's packets (firmware: system/flashlog.h)


def decode_log(b):
    """A reply from a puc's on-board log: 16 bytes of status, or 32 bytes carrying 26 bytes of a stored page.
    These come through the receiver whole, so the puc's packet counter is still in byte 0."""
    r = dict(type=LOG_REPLY, id=b[2])
    if b[3] == 1:
        r.update(kind="logdata", page=b[4], chunk=b[5], data=bytes(b[6:32]))
    else:
        r.update(kind="logstatus", state=("idle", "recording", "erasing")[min(b[4] & 15, 2)], full=bool(b[4] & 0x10),
                 streaming=bool(b[4] & 0x20), busy=bool(b[4] & 0x40), pages_used=b[5] | b[6] << 8, pages_total=b[7],
                 take=b[8] | b[9] << 8, token=b[10] | b[11] << 8, records=b[12] | b[13] << 8 | b[14] << 16, bad=b[15])
    return r


def decode(b):
    """Decode one 16-byte packet into a dict. 'kind' is 'motion', 'info', 'status', 'addr' or 'other'."""
    t, i = b[0], b[1]
    r = dict(type=t, id=i, kind="other")
    if t == 255:                                    # receiver: which address has which id
        r.update(kind="addr", address=b[2:8][::-1].hex().upper())
    elif t in (1, 4):
        w, x, y, z = quat_full(b)
        r.update(kind="motion", qw=w, qx=x, qy=y, qz=z)
        if t == 1:
            r["ax"], r["ay"], r["az"] = accel(b, 10)
    elif t in (2, 7):
        w, x, y, z = quat_packed(b)
        r.update(kind="motion", qw=w, qx=x, qy=y, qz=z, rssi_dbm=-b[15])
        r["ax"], r["ay"], r["az"] = accel(b, 9)
        if t == 2:
            r.update(health(b))
        else:
            r.update(button=b[2], sleep_ms=struct.unpack_from("<H", b, 3)[0])
    elif t == 0:
        r.update(kind="info", rssi_dbm=-b[15], **health(b))
    elif t == 3:
        r.update(kind="status", received=b[4], lost=b[5], windows_hit=b[6], windows_missed=b[7],
                 repeats=b[12], max_gap=b[13], rssi_dbm=-b[15])
    elif t == 6:                                   # button, and ms until the puc sleeps (65535 = not counting down)
        r.update(kind="info", button=b[2], sleep_ms=struct.unpack_from("<H", b, 3)[0], rssi_dbm=-b[15])
    return r


class Receiver:
    """Every receiver dongle plugged in, read as one. read() returns (packets, t), t from perf_counter().

    Each receiver numbers its own pucs from 0, so ids are made unique here: the first receiver keeps 0-9,
    the second gets 100-109, and so on. The order is the list of USB serial numbers in receivers.json
    (receivers not listed come after, by serial number), so the numbering is the same from run to run.
    A puc is identified by its address in any case; see pucs.json.
    """
    RESCAN_S = 2.0                                    # how often to check whether a receiver was added or removed

    def __init__(self):
        try:
            order = json.load(open(os.path.join(HERE, "receivers.json")))   # USB serial numbers, first receiver first
        except (FileNotFoundError, ValueError):
            order = []
        rank = lambda d: order.index(d.get("serial_number")) if d.get("serial_number") in order else len(order)
        found = sorted(hid.enumerate(VID, PID), key=lambda d: (rank(d), d.get("serial_number") or "", d["path"]))
        self.paths = [d["path"] for d in found]
        if not self.paths:
            raise OSError("no receiver found")
        self.devs = []
        try:
            for path in self.paths:
                dev = hid.device()
                dev.open_path(path)                   # raises OSError if held by another program
                dev.set_nonblocking(1)
                self.devs.append(dev)
        except OSError:
            self.close()
            raise
        self.count = len(self.devs)
        self.next_scan = time.perf_counter() + self.RESCAN_S

    def read(self, timeout_ms=100):
        end = time.perf_counter() + timeout_ms / 1000
        while True:
            out = []
            for n, dev in enumerate(self.devs):
                while True:
                    rep = dev.read(64)                # raises OSError if unplugged
                    if not rep:
                        break
                    rep = bytes(rep)
                    o = 0
                    while o + 16 <= len(rep):
                        if rep[o + 1] == LOG_REPLY and rep[o] != 255:   # no puc has id 0x6C, so this is a log reply
                            size = 32 if rep[o + 3] == 1 else 16
                            if o + size > len(rep):
                                break
                            p = decode_log(rep[o:o + size])
                        else:
                            size = 16
                            p = decode(rep[o:o + 16])
                        o += size
                        p["id"] += 100 * n
                        out.append(p)
            t = time.perf_counter()
            if out or t >= end:
                break
            time.sleep(0.001)
        if t >= self.next_scan:
            self.next_scan = t + self.RESCAN_S
            if sorted(d["path"] for d in hid.enumerate(VID, PID)) != sorted(self.paths):
                raise OSError("a receiver was added or removed")   # the caller reopens
        return out, t

    def send_log(self, puc_id, op, args=b""):
        """Send an on-board log command to one puc (its id as read() gives it), or to every puc with puc_id=None.
        Nothing confirms that it arrived: the caller watches the status replies and repeats it."""
        for n, dev in enumerate(self.devs):
            if puc_id is not None and puc_id // 100 != n:
                continue
            pkt = bytes([0, LOG_COMMAND, 255 if puc_id is None else puc_id % 100, op]) + bytes(args)
            dev.write(b"\x00" + pkt.ljust(64, b"\x00"))   # report id 0, then one 16-byte packet and padding

    def close(self):
        for dev in self.devs:
            try:
                dev.close()
            except Exception:
                pass
        self.devs = []


def fmt(v):
    return "" if v is None else ("%.5f" % v if isinstance(v, float) else str(v))


class Take:
    """One recording: writes motion.csv, status.csv and (on close) take.json."""

    def __init__(self, label="", out=TAKES):
        self.wall0 = time.time()
        self.t0 = time.perf_counter()
        stamp = datetime.fromtimestamp(self.wall0).strftime("%Y-%m-%d_%H-%M-%S")
        safe = "".join(c if c.isalnum() or c in "-_." else "_" for c in label.strip())
        self.folder = os.path.join(out, stamp + ("_" + safe if safe else ""))
        os.makedirs(self.folder)
        self.fm = open(os.path.join(self.folder, "motion.csv"), "w", newline="")
        self.fs = open(os.path.join(self.folder, "status.csv"), "w", newline="")
        self.wm, self.ws = csv.writer(self.fm), csv.writer(self.fs)
        self.wm.writerow(COLUMNS)
        self.ws.writerow(STATUS_COLUMNS)
        self.stats = {}                               # puc name -> dict

    def elapsed(self):
        return time.perf_counter() - self.t0

    def write(self, p, t, name, address=None):
        """p is a decoded packet, t its perf_counter() arrival time, name the puc's name."""
        t -= self.t0
        if p["kind"] == "status":
            self.ws.writerow(["%.6f" % t, name] + [p[c] for c in STATUS_COLUMNS[2:]])
            s = self.stats.get(name)
            if s:
                s["lost"] += p["lost"]; s["received"] += p["received"]
        elif p["kind"] == "motion":
            self.wm.writerow(["%.6f" % t, name, p["id"], p["type"]] + [fmt(p.get(c)) for c in COLUMNS[4:]])
            s = self.stats.setdefault(name, dict(id=p["id"], address=address, n=0, first=t, last=None,
                                                 max_gap=0.0, gaps=0, lost=0, received=0))
            if s["last"] is not None:
                g = t - s["last"]
                s["max_gap"] = max(s["max_gap"], g)
                s["gaps"] += g > GAP_S
            s["last"] = t
            s["n"] += 1

    def close(self):
        dur = self.elapsed()
        self.fm.close(); self.fs.close()
        summary = {
            "folder": self.folder,
            "started": datetime.fromtimestamp(self.wall0).isoformat(timespec="milliseconds"),
            "started_unix": self.wall0,
            "duration_s": round(dur, 3),
            "gap_threshold_s": GAP_S,
            "pucs": {name: dict(id=s["id"], address=s["address"], packets=s["n"],
                                rate_hz=round(s["n"] / max(s["last"] - s["first"], 1e-9), 1) if s["n"] > 1 else 0,
                                first_s=round(s["first"], 3), last_s=round(s["last"], 3),
                                max_gap_ms=round(s["max_gap"] * 1000, 1), gaps=s["gaps"],
                                receiver_lost=s["lost"], receiver_received=s["received"])
                     for name, s in sorted(self.stats.items())},
        }
        json.dump(summary, open(os.path.join(self.folder, "take.json"), "w"), indent=2)
        return summary


def main():
    ap = argparse.ArgumentParser(description="Record MoPuc tracker data from the receiver.")
    ap.add_argument("name", nargs="?", default="", help="label added to the take folder name")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this many seconds (default: until Ctrl-C)")
    ap.add_argument("--out", default=TAKES, help="folder that holds the takes")
    args = ap.parse_args()

    names = load_names()
    try:
        rx = Receiver()
    except OSError:
        sys.exit("Could not open the receiver. Is it plugged in, and are SlimeVR Server and the monitor closed?")

    take = Take(args.name, args.out)
    addr, window, seen = {}, {}, {}
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))

    def puc(i):
        a = addr.get(i)
        return names.get(a, a or "id%d" % i)

    next_print = 1.0
    print("Recording to %s  (Ctrl-C to stop)" % take.folder)
    while not stop:
        packets, t = rx.read()
        el = t - take.t0
        if args.seconds and el >= args.seconds:
            break
        for p in packets:
            if p["kind"] == "addr":
                addr[p["id"]] = p["address"]
                continue
            n = puc(p["id"])
            seen[n] = el
            take.write(p, t, n, addr.get(p["id"]))
            if p["kind"] == "motion":
                window[n] = window.get(n, 0) + 1
        if el >= next_print:
            line = "  ".join("%s %3d/s" % (n, window.get(n, 0)) if el - seen[n] < 3 else "%s SILENT" % n for n in sorted(seen))
            print("\r%6.0fs  %s   " % (el, line or "no puc data yet"), end="", flush=True)
            window = {}
            next_print += 1.0

    s = take.close()
    rx.close()
    print("\n\n%.1f s recorded" % s["duration_s"])
    for name, p in s["pucs"].items():
        print("  %-14s %6d motion packets  %6.1f/s  longest gap %7.1f ms  gaps over %d ms: %d"
              % (name, p["packets"], p["rate_hz"], p["max_gap_ms"], GAP_S * 1000, p["gaps"]))
    if not s["pucs"]:
        print("  no motion packets received (pucs at rest send none)")
    print(take.folder)


if __name__ == "__main__":
    main()
