#!/usr/bin/env python3
"""mopuc monitor: a live page showing every puc, with a record button.

    ./monitor.sh            then open http://127.0.0.1:8765 (it opens by itself)

One program reads the receiver and does both jobs, because only one can hold it at a time:
close SlimeVR Server before starting. Takes are written exactly as record.py writes them.
"""
import collections, json, os, subprocess, sys, threading, time, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from record import HERE, Receiver, Take, load_names
from puclog import LogManager

PORT = 8765
LOSS_WINDOW = 10      # status packets (about one a second) the loss figure is averaged over
RESUME_S = 3.0        # a puc heard again after this long a silence is treated as newly connected
SLEEP_SOON_MS = 3000  # a puc whose last reported sleep countdown was under this is taken to be asleep, not lost

lock = threading.Lock()
pucs = {}             # tracker id -> dict of live values
state = dict(receiver="starting", take=None, last_summary=None)
names = load_names()
names_mtime = 0.0
logs = LogManager()   # the pucs' on-board logs (puclog.py); used with the lock held
LOG_POLL_S = 10       # how often to ask the pucs how full their logs are, when nothing else is going on

# The suit: which body part each puc is on (placement.json, puc name -> place), and the calibration poses
# (poses.json, pose -> {"at": unix time, "q": {puc name: quaternion}}). The page turns these into a skeleton.
PLACES = ["pelvis", "chest", "head",
          "upperarm_l", "forearm_l", "hand_l", "thigh_l", "shank_l", "foot_l", "clavicle_l",
          "upperarm_r", "forearm_r", "hand_r", "thigh_r", "shank_r", "foot_r", "clavicle_r"]
POSES = ["stand", "tpose", "ski", "toes"]
PLACEMENT_FILE = os.path.join(HERE, "placement.json")
POSES_FILE = os.path.join(HERE, "poses.json")


def load_json(path):
    try:
        v = json.load(open(path))
        return v if isinstance(v, dict) else {}
    except (FileNotFoundError, ValueError):
        return {}


def save_json(path, value):
    tmp = path + ".tmp"
    json.dump(value, open(tmp, "w"), indent=1, sort_keys=True)
    os.replace(tmp, path)


placement = load_json(PLACEMENT_FILE)
poses = load_json(POSES_FILE)


def refresh_names():
    """Pick up edits to pucs.json without a restart. Call with the lock held."""
    global names, names_mtime
    try:
        m = os.path.getmtime(os.path.join(HERE, "pucs.json"))
    except OSError:
        return
    if m != names_mtime:
        try:
            names = load_names()
            names_mtime = m
        except ValueError:
            pass                                    # file half-written or invalid: keep the old names


def reader():
    """Owns the receiver: keeps the live table up to date and feeds the take when one is running."""
    while True:
        try:
            rx = Receiver()
        except OSError:
            with lock:
                state["receiver"] = "not found, or held by another program (SlimeVR Server?)"
            time.sleep(1)
            continue
        with lock:
            if rx.paths != state.get("paths"):          # a different set of receivers: the id numbering has changed
                pucs.clear()
                logs.__init__()
                state["paths"] = rx.paths
            state["receiver"] = "connected" if rx.count == 1 else "connected (%d receivers)" % rx.count
            for p in pucs.values():
                p["motion_n"] = 0
        tick = time.perf_counter()
        try:
            while True:
                packets, t = rx.read(50)
                with lock:
                    for p in packets:
                        if p["kind"] in ("logstatus", "logdata"):   # a puc's on-board log answering
                            logs.handle(p, t)
                            continue
                        d = pucs.setdefault(p["id"], dict(id=p["id"], address=None, seen=None, moved=None, motion_n=0,
                                                          rate=0, loss=collections.deque(maxlen=LOSS_WINDOW)))
                        if p["kind"] == "addr":
                            d["address"] = p["address"]
                            continue
                        if d["seen"] is None or t - d["seen"] > RESUME_S:
                            # Back from sleep or a dropout: the receiver's next loss count covers the silence,
                            # which says nothing about the link now, so start the loss figure afresh.
                            d["loss"].clear()
                            d["resumed"] = t
                            d.pop("sleep_ms", None)
                        d["seen"] = t
                        for k in ("rssi_dbm", "batt_pct", "batt_v", "temp_c", "sleep_ms"):
                            if k in p:
                                d[k] = p[k]
                        if p["kind"] == "motion":
                            d["moved"] = t
                            d["motion_n"] += 1
                            d["q"] = [p["qw"], p["qx"], p["qy"], p["qz"]]
                            if not any(d["q"]):          # all zeros: the puc is on the air but its sensor is not giving an orientation
                                d["q"] = None
                            if "ax" in p:
                                d["a"] = [p["ax"], p["ay"], p["az"]]
                        elif p["kind"] == "status":
                            if t - d.get("resumed", 0) > RESUME_S:
                                d["loss"].append((p["received"], p["lost"]))
                            d["late"] = p["received"] - p["windows_hit"]
                        if state["take"]:
                            a = d["address"]
                            state["take"].write(p, t, names.get(a, a or "id%d" % p["id"]), a)
                    if not logs.goal and not (logs.download and not logs.download["done"]) and t - state.get("log_polled", 0) > LOG_POLL_S:
                        state["log_polled"] = t
                        logs.poll(t)
                    for c in logs.tick(t):                   # commands for the on-board logs, repeated until answered
                        rx.send_log(*c)
                    if t - tick >= 1.0:
                        for d in pucs.values():
                            d["rate"] = round(d["motion_n"] / (t - tick))
                            d["motion_n"] = 0
                        tick = t
        except OSError:
            with lock:
                state["receiver"] = "unplugged"
            try:
                rx.close()
            except Exception:
                pass
            time.sleep(1)


TAKES_DIR = os.path.join(HERE, "takes")
takes_cache = dict(key=None, rows=[])


def takes_list():
    """Every take on disk, newest first. Re-read only when the takes folder changes or a take ends."""
    try:
        folders = sorted((f for f in os.listdir(TAKES_DIR) if os.path.isdir(os.path.join(TAKES_DIR, f))), reverse=True)
    except OSError:
        folders = []
    tk = state["take"]
    live = os.path.basename(tk.folder) if tk else None
    key = (tuple(folders), live, state.get("takes_rev", 0))
    if key != takes_cache["key"]:
        rows = []
        for f in folders:
            d = os.path.join(TAKES_DIR, f)
            row = dict(folder=f, name=f[20:] if len(f) > 20 else "", when=f[:19], recording=f == live, saved=False, files=[])
            try:
                row["files"] = sorted(x for x in os.listdir(d) if not x.startswith("."))
                row["bytes"] = sum(os.path.getsize(os.path.join(d, x)) for x in row["files"])
                if not row["recording"]:
                    with open(os.path.join(d, "take.json")) as fh:
                        j = json.load(fh)
                    row.update(saved=True, duration_s=j.get("duration_s"), pucs=len(j.get("pucs", {})),
                               packets=sum(p.get("packets", 0) for p in j.get("pucs", {}).values()))
            except (OSError, ValueError):
                pass                                     # no take.json: the take was cut off before it was closed
            rows.append(row)
        takes_cache.update(key=key, rows=rows)
    return takes_cache["rows"]


def snapshot():
    now = time.perf_counter()
    with lock:
        refresh_names()
        out = []
        for d in pucs.values():
            a = d["address"]
            rec = sum(r for r, _ in d["loss"]); lost = sum(l for _, l in d["loss"])
            out.append(dict(
                id=d["id"], address=a, name=names.get(a, a or "id%d" % d["id"]),
                age=None if d["seen"] is None else round(now - d["seen"], 2),
                still=None if d["moved"] is None else round(now - d["moved"], 2),
                sleep_ms=d.get("sleep_ms"), asleep=d.get("sleep_ms", 65535) <= SLEEP_SOON_MS,
                place=placement.get(names.get(a, a or "id%d" % d["id"])),
                rate=d["rate"], q=d.get("q"), a=d.get("a"), rssi=d.get("rssi_dbm"),
                batt_pct=d.get("batt_pct"), batt_v=d.get("batt_v"), temp_c=d.get("temp_c"),
                loss_pct=None if rec + lost == 0 else round(100 * lost / (rec + lost), 1)))
        tk = state["take"]
        snap = logs.snapshot(now)
        for o in out:                                    # each puc's on-board log, if its firmware has one
            o["log"] = snap.get(o["id"]) if snap.get(o["id"], {}).get("state") else None
        dl = logs.download
        log = dict(busy=logs.goal["kind"] if logs.goal else None, token=logs.token,
                   unmet=[o["name"] for o in out if o["id"] in logs.goal_unmet],
                   download=None if not dl else dict(folder=os.path.relpath(dl["folder"], HERE), done=dl["done"], summary=dl["summary"],
                                                     pucs=len(dl["names"]), progress=round(sum((logs.pucs[i].progress() or 0) if logs.pucs[i].result is None else 1 for i in dl["names"]) / max(1, len(dl["names"])), 3)))
        return dict(receiver=state["receiver"], pucs=sorted(out, key=lambda p: p["name"]), log=log,
                    recording=None if tk is None else dict(folder=os.path.relpath(tk.folder, HERE), elapsed=round(tk.elapsed(), 1)),
                    last=state["last_summary"], places=PLACES, poses=poses,
                    takes=takes_list(), takes_dir=TAKES_DIR)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype="application/json", code=200):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/state":
            self.send(snapshot())
        elif self.path in ("/", "/index.html"):
            self.send(open(os.path.join(HERE, "monitor.html"), "rb").read(), "text/html; charset=utf-8")
        else:
            self.send({"error": "not found"}, code=404)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            body = {}
        if self.path == "/record/start":
            with lock:
                if state["take"] is None:
                    refresh_names()
                    state["take"] = Take(str(body.get("name", "")))
                    state["last_summary"] = None
                    logs.start(time.perf_counter())      # every puc that can starts its on-board log too
                    logs.download = None
                    # what was on which body part, and the calibration poses, as they were when the take began
                    save_json(os.path.join(state["take"].folder, "suit.json"), dict(placement=placement, poses=poses))
            self.send(snapshot())
        elif self.path == "/record/stop":
            with lock:
                tk, state["take"] = state["take"], None
                if tk:
                    # again at the end: poses taken during the take (in view of the cameras) belong to it
                    save_json(os.path.join(tk.folder, "suit.json"), dict(placement=placement, poses=poses))
                    s = tk.close()
                    logs.stop(time.perf_counter())
                    s["folder"] = os.path.relpath(s["folder"], HERE)
                    state["last_summary"] = s
                    state["takes_rev"] = state.get("takes_rev", 0) + 1
            self.send(snapshot())
        elif self.path == "/log/download":             # read the on-board logs back into the last take's folder
            with lock:
                last = state["last_summary"]
                if state["take"] is None and last and not (logs.download and not logs.download["done"]):
                    folder = os.path.join(HERE, last["folder"])
                    for f in ("onboard.csv", "onboard.json"):
                        try:
                            os.remove(os.path.join(folder, f))
                        except OSError:
                            pass
                    refresh_names()
                    t = time.perf_counter()
                    ids = {i: names.get(pucs[i]["address"], pucs[i]["address"] or "id%d" % i) for i, d in logs.pucs.items()
                           if i in pucs and d.status and t - d.heard < 30}
                    logs.begin_download(t, folder, ids)
            self.send(snapshot())
        elif self.path == "/log/erase":                # clear every puc's on-board log
            with lock:
                if state["take"] is None and not (logs.download and not logs.download["done"]):
                    logs.erase(time.perf_counter())
            self.send(snapshot())
        elif self.path == "/reveal":                   # {"folder": "<take folder name>"}: show it in the Finder ("" = the takes folder)
            f = os.path.basename(str(body.get("folder", "")))
            target = os.path.join(TAKES_DIR, f) if f else TAKES_DIR
            ok = os.path.isdir(target)
            if ok:
                subprocess.Popen(["open", "-R", target] if f else ["open", target])
            self.send({"ok": ok})
        elif self.path == "/placement":                # {"name": "puc07", "place": "thigh_l"}; place "" takes the puc off the suit
            name, place = str(body.get("name", "")), str(body.get("place", ""))
            with lock:
                if name and (place in PLACES or place == ""):
                    for other in [k for k, v in placement.items() if v == place and k != name]:
                        del placement[other]             # one puc per place
                    if place:
                        placement[name] = place
                    else:
                        placement.pop(name, None)
                    save_json(PLACEMENT_FILE, placement)
            self.send(snapshot())
        elif self.path == "/pose":                     # {"pose": "stand"}: remember every puc's orientation right now
            pose = str(body.get("pose", ""))
            with lock:
                if pose in POSES:
                    refresh_names()
                    q = {names.get(d["address"], d["address"] or "id%d" % d["id"]): d["q"] for d in pucs.values() if d.get("q")}
                    poses[pose] = dict(at=time.time(), q=q)
                    if pose == "stand":                  # the other poses are measured from the stand, so they go with it
                        for other in POSES[1:]:
                            poses.pop(other, None)
                    save_json(POSES_FILE, poses)
                elif pose == "clear":
                    poses.clear()
                    save_json(POSES_FILE, poses)
            self.send(snapshot())
        else:
            self.send({"error": "not found"}, code=404)


def main():
    threading.Thread(target=reader, daemon=True).start()
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    except OSError:
        sys.exit("Port %d is in use: is the monitor already running?" % PORT)
    url = "http://127.0.0.1:%d" % PORT
    print("mopuc monitor at %s  (Ctrl-C to quit)" % url)
    if "--no-browser" not in sys.argv:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    with lock:
        if state["take"]:
            print("Closing the running take:", state["take"].close()["folder"])
            state["take"] = None


if __name__ == "__main__":
    main()
