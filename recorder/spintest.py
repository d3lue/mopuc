"""Spin test: how far is each puc's heading off after fast turns?

Tape the pucs together into one block. Record a take in which the block rests against a fixed edge,
is spun, and is put back against the same edge, as often as you like. Every rest should then show the
same heading as the first one; what is left over is the error the spin put in.

    python3 spintest.py <take folder>

Uses onboard.csv for a puc when the take has it (complete, evenly timed), motion.csv otherwise.
"""
import bisect, collections, csv, json, math, os, sys

STEP = 0.1          # s, grid the rests are looked for on
MOVING_DEG = 3.0    # turned more than this in 0.3 s = moving (a resting puc's packets jitter by about 1 deg)
REST_S = 2.5        # a rest is at least this long


def mul(a, b):
    return (a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0])


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def angle(a, b):
    return 2 * math.degrees(math.acos(min(1, abs(sum(x * y for x, y in zip(a, b))))))


def yaw_tilt(q):
    """Split a world-frame rotation into the turn about vertical and the tilt that is left."""
    if q[0] < 0:
        q = tuple(-x for x in q)
    yaw = math.degrees(2 * math.atan2(q[3], q[0]))
    return (yaw + 180) % 360 - 180, math.degrees(2 * math.acos(min(1, math.hypot(q[0], q[3]))))


def load(folder):
    T, Q, src = collections.defaultdict(list), collections.defaultdict(list), {}
    ob = os.path.join(folder, 'onboard.csv')
    if os.path.exists(ob):
        for r in csv.DictReader(open(ob)):
            T[r['puc']].append(float(r['t'])); Q[r['puc']].append(tuple(float(r[k]) for k in ('qw', 'qx', 'qy', 'qz')))
        for p in T:
            src[p] = 'on-board log'
            order = sorted(range(len(T[p])), key=T[p].__getitem__)
            T[p], Q[p] = [T[p][i] for i in order], [Q[p][i] for i in order]
    logged = set(T)
    for r in csv.DictReader(open(os.path.join(folder, 'motion.csv'))):
        if r['qw'] and r['puc'] not in logged:
            T[r['puc']].append(float(r['t'])); Q[r['puc']].append(tuple(float(r[k]) for k in ('qw', 'qx', 'qy', 'qz')))
            src[r['puc']] = 'radio'
    return T, Q, src


def main(folder):
    T, Q, src = load(folder)
    def travelled(p):  # deg, coarse: pucs lying elsewhere on the desk are left out
        return sum(angle(Q[p][i], Q[p][i - 20]) for i in range(20, len(Q[p]), 20))
    pucs = sorted(p for p in T if len(T[p]) > 200 and travelled(p) > 2000)
    if not pucs:
        raise SystemExit('no puc with enough data in ' + folder)
    end = max(T[p][-1] for p in pucs)

    def at(p, t):
        i = bisect.bisect_right(T[p], t) - 1
        return Q[p][max(i, 0)]

    # rests: every puc quiet at once
    grid = [i * STEP for i in range(int(end / STEP) + 1)]
    quiet = [all(angle(at(p, t), at(p, t - 0.3)) < MOVING_DEG for p in pucs) for t in grid]
    rests, start = [], None
    for i, ok in enumerate(quiet + [False]):
        if ok and start is None:
            start = i
        elif not ok and start is not None:
            if (i - start) * STEP >= REST_S:
                rests.append((grid[start], grid[i - 1]))
            start = None
    print('pucs: ' + ', '.join('%s (%s, %d samples)' % (p, src[p], len(T[p])) for p in pucs))
    print('rests found: ' + ', '.join('%.0f-%.0f s' % r for r in rests))
    if len(rests) < 2:
        raise SystemExit('need at least two rests (block still against the edge for 3 s or more)')

    ref = {p: at(p, rests[0][1] - 0.3) for p in pucs}
    spins = []
    for (a0, a1), (b0, b1) in zip(rests, rests[1:]):
        row = {}
        for p in pucs:
            i0, i1 = bisect.bisect_left(T[p], a1 - 0.3), bisect.bisect_right(T[p], b0 + 0.3)
            turn, peak, gap, unsure = 0.0, 0.0, 0.0, 0
            for i in range(max(i0, 1), i1):
                dt = T[p][i] - T[p][i - 1]
                dq = mul(Q[p][i], conj(Q[p][i - 1]))
                y, _ = yaw_tilt(dq)
                turn += y
                gap = max(gap, dt)
                if abs(y) > 90:
                    unsure += 1          # more than a quarter turn between two samples: the count can slip
                j = bisect.bisect_left(T[p], T[p][i] - 0.05)
                if j < i and T[p][i] - T[p][j] > 0.03:
                    peak = max(peak, angle(Q[p][i], Q[p][j]) / (T[p][i] - T[p][j]))
            row[p] = dict(turns=turn / 360, peak=peak, gap=gap, unsure=unsure)
        spins.append(row)

    print('\nheading at each rest, against the first rest (deg; should be 0) | tilt change (should be 0, else the block sat differently)')
    print('%-22s' % 'rest' + ''.join('%-16s' % p for p in pucs))
    heading = []
    for k, (r0, r1) in enumerate(rests):
        h = {}
        line = '%d  %5.0f-%-5.0f s      ' % (k, r0, r1)
        for p in pucs:
            y, tilt = yaw_tilt(mul(at(p, r1 - 0.3), conj(ref[p])))
            y0, _ = yaw_tilt(mul(at(p, r0 + 0.5), conj(ref[p])))
            h[p] = y
            line += '%+6.1f | %4.1f   ' % (y, tilt)
        heading.append(h)
        print(line)

    print('\neach spin: turns counted (+ = anticlockwise seen from above), peak rate, heading error it added, error per turn')
    for k, row in enumerate(spins):
        print('spin %d (between rest %d and %d)' % (k + 1, k, k + 1))
        best = [p for p in pucs if src[p] != 'radio' and not row[p]['unsure']] or sorted(pucs, key=lambda p: (row[p]['unsure'], row[p]['gap']))
        turns = row[best[0]]['turns']
        for p in pucs:
            s = row[p]
            added = (heading[k + 1][p] - heading[k][p] + 180) % 360 - 180
            note = '' if not s['unsure'] else '  (count unsure: %d big steps, longest gap %.2f s)' % (s['unsure'], s['gap'])
            per = ('%+.2f deg/turn = %+.2f%%' % (added / abs(turns), 100 * added / (360 * turns))) if abs(turns) > 1 else '-'
            print('  %-7s turns %+6.1f  peak %5.0f deg/s  added %+6.1f deg  %s%s' % (p, s['turns'], s['peak'], added, per, note))
        print('  turns taken from %s: %+.1f' % (best[0], turns))
    print('\nA scale error shows as the same %% on every spin, with the added error changing sign when the direction does.')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1])
