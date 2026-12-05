"""The pucs' on-board logs, driven over the radio.

Each puc can keep a complete copy of a take in its own flash (firmware: system/flashlog.c), which the radio's
losses do not touch. This module starts and stops those logs with a take, reads them back afterwards and puts
their samples on the take's timeline.

The receiver relays a 16-byte command to a puc and passes the puc's replies back, but nothing confirms that a
command arrived, so everything here works by repetition: a command is sent again until the puc's status shows
it took effect, and a page is asked for again until every piece of it has come in and its checksum is right.

LogManager is fed every log packet the receiver delivers (handle) and asked regularly what to send (tick).
It never touches the receiver itself, so it can be driven from whichever thread owns the receiver.
"""
import csv, json, math, os, statistics, struct, time

OP_START, OP_STOP, OP_ERASE, OP_STATUS, OP_SEND, OP_CANCEL = 1, 2, 3, 4, 5, 6
CHUNK = 26
PAGE = 4096
MAGIC = 0x4C504F4D
COLUMNS = ["t", "puc", "qw", "qx", "qy", "qz", "ax", "ay", "az", "t_puc_ms", "log_take"]


def crc16(data, crc=0xFFFF):
    """Zephyr's crc16_ccitt()."""
    for b in data:
        e = (crc ^ b) & 0xFF
        f = (e ^ (e << 4)) & 0xFF
        crc = ((crc >> 8) ^ (f << 8) ^ (f << 3) ^ (f >> 4)) & 0xFFFF
    return crc


class Page:
    def __init__(self):
        self.data = bytearray(b"\xff" * PAGE)
        self.got = set()
        self.chunks = None      # how many chunks the page has, once chunk 0 has said
        self.bad = False        # the puc holds no sound log page here
        self.done = False
        self.retries = 0

    def add(self, chunk, data):
        if self.done or chunk * CHUNK >= PAGE:
            return
        self.data[chunk * CHUNK:chunk * CHUNK + CHUNK] = data[:min(CHUNK, PAGE - chunk * CHUNK)]
        self.got.add(chunk)
        if chunk == 0:
            magic, take, seq, base, count, version = struct.unpack_from("<IHHIBB", self.data, 0)
            if magic != MAGIC or not 1 <= count <= 255:
                self.bad = self.done = True
                return
            self.chunks = math.ceil((16 + count * 16) / CHUNK)
        if self.chunks and all(c in self.got for c in range(self.chunks)):
            count = self.data[12]
            crc = struct.unpack_from("<H", self.data, 14)[0]
            if crc16(self.data[16:16 + count * 16], crc16(self.data[:14])) == crc:
                self.done = True
            else:                                   # a piece arrived wrong: start the page again
                self.retries += 1
                self.got.clear()
                self.chunks = None
                if self.retries > 4:
                    self.bad = self.done = True

    def missing(self):
        """Runs (first chunk, last chunk) still to come; the whole page if chunk 0 is not in yet."""
        if self.done:
            return []
        if self.chunks is None:
            return [(0, 255)]
        runs, start = [], None
        for c in range(self.chunks + 1):
            if c < self.chunks and c not in self.got:
                start = c if start is None else start
            elif start is not None:
                runs.append((start, c - 1))
                start = None
        return runs

    def records(self):
        magic, take, seq, base, count, version = struct.unpack_from("<IHHIBB", self.data, 0)
        return take, seq, [(base + r[0],) + r[1:] for r in (struct.unpack_from("<H4h3h", self.data, 16 + 16 * i) for i in range(count))]


class PucLog:
    """What we know of one puc's log, and the state of reading it back."""

    def __init__(self, puc_id):
        self.id = puc_id
        self.status = None
        self.status_t = 0.0
        self.heard = 0.0            # last log packet of any kind
        self.pages = {}
        self.want = None            # range of pages being read back, or None
        self.last_ask = 0.0
        self.last_data = 0.0
        self.asks = 0
        self.result = None          # summary once the read-back has been written out

    def progress(self):
        if self.want is None:
            return None
        n = len(self.want)
        return 1.0 if not n else sum(self.pages[p].done for p in self.want if p in self.pages) / n

    def complete(self):
        return self.want is not None and all(p in self.pages and self.pages[p].done for p in self.want)


class LogManager:
    REPEAT_S = 0.3          # how often an unanswered command is sent again
    STALL_S = 0.35          # no data for this long means the puc has finished what it was asked for, or lost the request
    SILENT_S = 8.0          # a puc that says nothing for this long is given up on

    def __init__(self):
        self.pucs = {}                  # id -> PucLog
        self.goal = None                # None, or dict(kind="start"|"stop"|"erase", token=..., until=..., ids=set or None)
        self.token = 0
        self.last_goal_send = 0.0
        self.download = None            # dict(folder=..., names={id: name}, started=..., done=bool)
        self.goal_unmet = []            # pucs that never confirmed the last start, stop or erase

    # --- what comes in -------------------------------------------------------------------------------
    def handle(self, p, t):
        d = self.pucs.setdefault(p["id"], PucLog(p["id"]))
        d.heard = t
        if p["kind"] == "logstatus":
            d.status, d.status_t = p, t
        elif p["kind"] == "logdata" and d.want is not None and p["page"] in d.want:
            d.pages.setdefault(p["page"], Page()).add(p["chunk"], p["data"])
            d.last_data = t

    # --- what the caller asks for --------------------------------------------------------------------
    def start(self, t, ids=None):
        """Start every puc's log (or only `ids`). Returns the token that names this take on the pucs."""
        self.token = (int(time.time()) & 0xFFFF) or 1
        self.goal = dict(kind="start", token=self.token, until=t + 4, ids=ids)
        self.last_goal_send = 0
        return self.token

    def stop(self, t, ids=None):
        self.goal = dict(kind="stop", until=t + 4, ids=ids)
        self.last_goal_send = 0

    def erase(self, t, ids=None):
        self.goal = dict(kind="erase", until=t + 60, ids=ids)
        self.last_goal_send = 0
        for d in self.pucs.values():
            d.want, d.pages, d.result = None, {}, None

    def poll(self, t):
        """Ask every puc for a status packet (they only volunteer one while their log is busy)."""
        self.goal = self.goal or dict(kind="status", until=t + 1.5, ids=None)

    def begin_download(self, t, folder, names):
        """Read back everything the pucs hold into `folder`. names: puc id -> puc name, for the pucs to read."""
        self.download = dict(folder=folder, names=dict(names), started=t, done=False, summary=None)
        for i in names:
            d = self.pucs.setdefault(i, PucLog(i))
            d.pages, d.result, d.want, d.asks = {}, None, None, 0
            d.last_ask = d.last_data = 0.0

    def goal_met(self, d):
        g, s = self.goal, d.status
        if s is None:
            return False
        if g["kind"] == "start":
            return (s["state"] == "recording" and s["token"] == g["token"]) or s["full"]
        if g["kind"] == "stop":
            return s["state"] == "idle" and not s["busy"]
        if g["kind"] == "erase":
            return s["state"] == "idle" and not s["busy"] and s["pages_used"] == 0
        return True

    # --- what goes out -------------------------------------------------------------------------------
    def tick(self, t):
        """Returns the commands to send now: a list of (puc id or None for all, op, args)."""
        out = []
        g = self.goal
        if g:
            ids = list(g["ids"]) if g["ids"] is not None else [i for i, d in self.pucs.items() if t - d.heard < self.SILENT_S]
            sent = g.get("first")
            # a puc has done it once a status newer than our first send says so
            pending = [i for i in ids if not (sent and i in self.pucs and self.pucs[i].status_t > sent and self.goal_met(self.pucs[i]))]
            if t > g["until"] or (sent and not pending):
                self.goal_unmet = pending if t > g["until"] else []
                self.goal = None
            elif t - self.last_goal_send >= (1.0 if g["kind"] == "erase" else self.REPEAT_S):
                self.last_goal_send = t
                g.setdefault("first", t)
                op, args = dict(start=(OP_START, bytes([0, g.get("token", 0) & 255, g.get("token", 0) >> 8])), stop=(OP_STOP, b""),
                                erase=(OP_ERASE, b""), status=(OP_STATUS, b""))[g["kind"]]
                # the first time, one broadcast reaches every puc at once; after that only the ones still to answer
                out += [(None, op, args)] if not sent and g["ids"] is None else [(i, op, args) for i in pending]
        dl = self.download
        if dl and not dl["done"] and not (g and g["kind"] in ("start", "stop", "erase")):
            for i in dl["names"]:
                d = self.pucs[i]
                if d.result is not None:
                    continue
                if d.want is None:                              # first find out how much the puc holds
                    if d.status and d.status_t >= dl["started"] and d.status["state"] == "idle" and not d.status["busy"]:
                        d.want = range(d.status["pages_used"])
                    elif t - d.last_ask >= self.REPEAT_S:
                        d.last_ask = t
                        out.append((i, OP_STATUS, b""))
                    if d.want is None:
                        if t - max(d.heard, dl["started"]) > self.SILENT_S:
                            d.result = dict(error="no answer from the puc")
                        continue
                if d.complete():
                    d.result = self.write_out(d, dl)
                    continue
                if t - max(d.heard, dl["started"]) > self.SILENT_S:
                    d.result = self.write_out(d, dl, error="the puc stopped answering")
                    continue
                streaming = d.status and d.status["streaming"] and d.status_t > d.last_ask
                if t - d.last_ask < self.REPEAT_S or (t - d.last_data < self.STALL_S and (streaming or t - d.last_ask < 1.0)):
                    continue
                # ask for what is still missing: whole runs of untouched pages first, then the holes
                runs = []
                todo = [q for q in d.want if not (q in d.pages and d.pages[q].done)]
                while todo and len(runs) < 4:
                    q = todo.pop(0)
                    page = d.pages.get(q)
                    if page is None or page.chunks is None:
                        last = q
                        while todo and todo[0] == last + 1 and (todo[0] not in d.pages or d.pages[todo[0]].chunks is None):
                            last = todo.pop(0)
                        runs.append((q, 0, last, 255))
                    else:
                        for a, b in page.missing()[:4 - len(runs)]:
                            runs.append((q, a, q, b))
                if d.asks:
                    out.append((i, OP_CANCEL, b""))             # whatever was still queued on the puc is stale now
                out += [(i, OP_SEND, bytes(r)) for r in runs]
                d.last_ask = t
                d.asks += 1
            if all(self.pucs[i].result is not None for i in dl["names"]):
                dl["done"] = True
                dl["summary"] = self.finish(dl)
        return out

    # --- writing a read-back out ---------------------------------------------------------------------
    def write_out(self, d, dl, error=None):
        """Put one puc's samples on the take's timeline and append them to onboard.csv. Returns a summary."""
        name = dl["names"][d.id]
        recs, bad, takes = [], 0, set()
        for q in (d.want or []):
            page = d.pages.get(q)
            if page is None or not page.done or page.bad:
                bad += 1
                continue
            take, seq, rr = page.records()
            takes.add(take)
            recs += [(take,) + r for r in rr]
        res = dict(puc=name, samples=len(recs), pages=len(d.want or []), pages_missing=bad, log_takes=sorted(takes), requests=d.asks)
        if error:
            res["error"] = error
        if not recs:
            return res
        # the puc's clock against the take's: a full-precision radio packet carries the same numbers as a log sample
        offset, live = None, {}
        try:
            for r in csv.DictReader(open(os.path.join(dl["folder"], "motion.csv"))):
                if r["puc"] == name and r["type"] == "1" and r["qw"]:
                    live.setdefault(tuple(round(float(r[k]) * 32768) for k in ("qx", "qy", "qz", "qw")), []).append(float(r["t"]))
        except OSError:
            pass
        index = {}
        for rec in recs:
            index.setdefault(rec[2:6], []).append(rec[1])
        diffs = [live[q][0] * 1000 - ts[0] for q, ts in index.items() if len(ts) == 1 and q in live and len(live[q]) == 1]
        if len(diffs) >= 8:
            offset = statistics.median(diffs)
            dev = sorted(abs(x - offset) for x in diffs)
            # the radio adds a few ms of delay to every packet it delivers; the earliest arrivals are the truest
            res.update(matched=len(diffs), offset_ms=round(offset, 1), spread_ms=round(dev[len(dev) // 2], 1), spread95_ms=round(dev[int(len(dev) * .95)], 1))
        else:
            res["matched"] = len(diffs)
            res["note"] = "too few samples in common with the radio stream to place this log in time"
        path = os.path.join(dl["folder"], "onboard.csv")
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(COLUMNS)
            for take, t_ms, x, y, z, qw, ax, ay, az in recs:
                w.writerow(["" if offset is None else "%.4f" % ((t_ms + offset) / 1000), name, "%.5f" % (qw / 32768), "%.5f" % (x / 32768),
                            "%.5f" % (y / 32768), "%.5f" % (z / 32768), "%.5f" % (ax / 128), "%.5f" % (ay / 128), "%.5f" % (az / 128), t_ms, take])
        if len(recs) > 1:
            span = (recs[-1][1] - recs[0][1]) / 1000
            res.update(span_s=round(span, 1), rate_hz=round(len(recs) / span, 1) if span > 0 else 0)
        return res

    def finish(self, dl):
        summary = dict(token=self.token, seconds=round(time.perf_counter() - dl["started"], 1),
                       pucs={dl["names"][i]: self.pucs[i].result for i in dl["names"]})
        with open(os.path.join(dl["folder"], "onboard.json"), "w") as f:
            json.dump(summary, f, indent=1)
        return summary

    # --- for a status display ------------------------------------------------------------------------
    def snapshot(self, t):
        out = {}
        for i, d in self.pucs.items():
            s = d.status
            out[i] = dict(heard=round(t - d.heard, 1), state=s and s["state"], pages_used=s and s["pages_used"], pages_total=s and s["pages_total"],
                          records=s and s["records"], full=bool(s and s["full"]), bad=s and s["bad"], token=s and s["token"],
                          progress=d.progress(), result=d.result)
        return out
