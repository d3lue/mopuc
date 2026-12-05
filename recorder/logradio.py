#!/usr/bin/env python3
"""Drive the pucs' on-board logs over the radio from the command line (the monitor must not be running).

    .venv/bin/python logradio.py status
    .venv/bin/python logradio.py start | stop | erase
    .venv/bin/python logradio.py download <folder> [puc ...]     read back what the pucs hold into <folder>/onboard.csv
"""
import json, os, sys, time
from record import Receiver, load_names
from puclog import LogManager

what = sys.argv[1] if len(sys.argv) > 1 else "status"
rx, lm, names, addr = Receiver(), LogManager(), load_names(), {}


def pump(seconds, until=lambda: False):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end and not until():
        packets, t = rx.read(20)
        for p in packets:
            if p["kind"] == "addr":
                addr[p["id"]] = names.get(p["address"], p["address"])
            elif p["kind"].startswith("log"):
                lm.handle(p, t)
        for c in lm.tick(t):
            rx.send_log(*c)


def show():
    for i, s in sorted(lm.snapshot(time.perf_counter()).items()):
        print("%-7s %-9s pages %s/%s records %s%s%s" % (addr.get(i, i), s["state"], s["pages_used"], s["pages_total"], s["records"],
                                                          " FULL" if s["full"] else "", " bad=%d" % s["bad"] if s["bad"] else ""))


pump(0.5)                                    # learn which id is which puc
t = time.perf_counter()
if what == "status":
    lm.poll(t); pump(2)
elif what in ("start", "stop", "erase"):
    getattr(lm, what)(t); pump(65 if what == "erase" else 5, lambda: lm.goal is None)
    if lm.goal_unmet:
        print("no confirmation from:", [addr.get(i, i) for i in lm.goal_unmet])
elif what == "download":
    folder = sys.argv[2]
    os.makedirs(folder, exist_ok=True)
    lm.poll(t); pump(2)
    ids = [i for i in lm.pucs if not sys.argv[3:] or addr.get(i) in sys.argv[3:]]
    t0 = time.perf_counter()
    lm.begin_download(t0, folder, {i: addr.get(i, "id%d" % i) for i in ids})
    last = [0]

    def done():
        if time.perf_counter() - last[0] > 2:
            last[0] = time.perf_counter()
            print("  " + "  ".join("%s %d%%" % (addr.get(i, i), 100 * (lm.pucs[i].progress() or 0)) for i in ids), flush=True)
        return lm.download["done"]
    pump(900, done)
    print(json.dumps(lm.download["summary"], indent=1))
show()
