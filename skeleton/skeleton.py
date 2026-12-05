#!/usr/bin/env python3
"""mopuc skeleton: a 15-segment humanoid fitted to one dancer from a camera take (Paqarina 26-point format).

    python skeleton.py fit <camera take folder> [-o dancer.json]   measure the dancer, write the skeleton, report the fit

A camera take folder holds points3d_world.npz, body (frames, 26, 3) in metres, Z up, and take.json (see the
sample take's README). Everything here is in that world frame.

THE MODEL. Fifteen rigid segments, one per puc: pelvis, chest, head, and left/right upper arm, forearm, hand,
thigh, shank, foot. Each of the 26 camera points is fixed to one segment at a constant offset, measured from the
take. Given the pelvis position and the orientation of every segment, `forward()` returns the 26 points.

SEGMENT FRAMES. A segment's orientation is a rotation matrix world <- segment whose columns are the segment's
right, forward and up, as they are when the dancer stands upright with the arms hanging at the sides and the
palms facing the thighs: in that pose every segment's frame equals the dancer's frame (X to the dancer's right,
Y forward, Z up). So a limb's bone runs along its -Z, and a foot's toes along its +Y.

WHAT THE CAMERAS SEE. `camera_frames()` computes each segment's frame from the points. A limb's direction is
always known, but its twist about the bone is known only while the elbow or knee is bent (the forearm or shank
shows which way the hinge points); `twist` (0 to 1) says how well. The hands have no points beyond the wrist, so
the cameras give nothing for them.
"""
import argparse, json, os, sys

import numpy as np

JOINTS = ["nose", "eye_l", "eye_r", "ear_l", "ear_r", "shoulder_l", "shoulder_r", "elbow_l", "elbow_r", "wrist_l", "wrist_r",
          "hip_l", "hip_r", "knee_l", "knee_r", "ankle_l", "ankle_r", "head", "neck", "pelvis",
          "bigtoe_l", "bigtoe_r", "smalltoe_l", "smalltoe_r", "heel_l", "heel_r"]
J = {n: i for i, n in enumerate(JOINTS)}

# segment: (parent segment, point at its origin, points fixed to it). The origin point of a segment is fixed to its parent.
SEGMENTS = {
    "pelvis":     (None,         "pelvis",     ["pelvis", "hip_l", "hip_r"]),
    "chest":      ("pelvis",     "pelvis",     ["neck", "shoulder_l", "shoulder_r"]),
    "head":       ("chest",      "neck",       ["head", "nose", "eye_l", "eye_r", "ear_l", "ear_r"]),
    "upperarm_l": ("chest",      "shoulder_l", ["elbow_l"]),
    "forearm_l":  ("upperarm_l", "elbow_l",    ["wrist_l"]),
    "hand_l":     ("forearm_l",  "wrist_l",    []),
    "upperarm_r": ("chest",      "shoulder_r", ["elbow_r"]),
    "forearm_r":  ("upperarm_r", "elbow_r",    ["wrist_r"]),
    "hand_r":     ("forearm_r",  "wrist_r",    []),
    "thigh_l":    ("pelvis",     "hip_l",      ["knee_l"]),
    "shank_l":    ("thigh_l",    "knee_l",     ["ankle_l"]),
    "foot_l":     ("shank_l",    "ankle_l",    ["heel_l", "bigtoe_l", "smalltoe_l"]),
    "thigh_r":    ("pelvis",     "hip_r",      ["knee_r"]),
    "shank_r":    ("thigh_r",    "knee_r",     ["ankle_r"]),
    "foot_r":     ("shank_r",    "ankle_r",    ["heel_r", "bigtoe_r", "smalltoe_r"]),
}
ORDER = list(SEGMENTS)  # parents come before children
LIMBS = {  # hinged pairs: (upper segment, lower segment, top, hinge, end, the bend's sign)
    "arm_l": ("upperarm_l", "forearm_l", "shoulder_l", "elbow_l", "wrist_l", +1),
    "arm_r": ("upperarm_r", "forearm_r", "shoulder_r", "elbow_r", "wrist_r", +1),
    "leg_l": ("thigh_l", "shank_l", "hip_l", "knee_l", "ankle_l", -1),
    "leg_r": ("thigh_r", "shank_r", "hip_r", "knee_r", "ankle_r", -1),
}


def unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    with np.errstate(invalid="ignore", divide="ignore"):
        return v / n


def frame(right=None, forward=None, up=None, keep="up"):
    """Rotation matrices (..., 3, 3) with columns right, forward, up, from two rough directions; `keep` is kept exact."""
    if keep == "up":
        up = unit(up)
        if right is not None:
            forward = unit(np.cross(up, right))
        else:
            forward = unit(forward - up * np.sum(forward * up, axis=-1, keepdims=True))
        right = np.cross(forward, up)
    elif keep == "right":
        right = unit(right)
        forward = unit(np.cross(up, right))
        up = np.cross(right, forward)
    elif keep == "forward":
        forward = unit(forward)
        up = unit(np.cross(right, forward))
        right = np.cross(forward, up)
    return np.stack([right, forward, up], axis=-1)


def camera_frames(P):
    """Segment orientations as far as the camera points give them.

    P: (frames, 26, 3). Returns {segment: (R (frames, 3, 3), twist (frames,))}. R is NaN where its points are missing.
    twist is 1 where the whole orientation is measured, and falls to 0 where only the bone's direction is (a straight
    limb): there the twist in R is borrowed from the trunk and should not be trusted. Hands are not returned.
    """
    p = lambda name: P[:, J[name]].astype(float)
    ones = np.ones(len(P))
    out = {}
    trunk_up = p("neck") - p("pelvis")
    out["pelvis"] = (frame(right=p("hip_r") - p("hip_l"), up=trunk_up, keep="right"), ones)
    out["chest"] = (frame(right=p("shoulder_r") - p("shoulder_l"), up=trunk_up, keep="up"), ones)
    out["head"] = (frame(right=p("ear_r") - p("ear_l"), up=p("head") - p("neck"), keep="right"), ones)
    for upper, lower, a, b, c, sign in LIMBS.values():
        u, f = unit(p(b) - p(a)), unit(p(c) - p(b))
        hinge = sign * np.cross(u, f)  # the dancer's right while the joint is bent; its length is the sine of the bend
        bend = np.linalg.norm(hinge, axis=-1)
        twist = np.clip((bend - 0.17) / (0.5 - 0.17), 0, 1)  # nothing below 10 degrees of bend, full from 30
        trunk = out["chest" if "arm" in upper else "pelvis"][0]
        for seg, d in ((upper, u), (lower, f)):
            # straight limb: borrow the trunk axis that is least parallel to the bone, turned to agree with the hinge
            cand = np.cross(d[:, None, :], np.swapaxes(trunk, 1, 2)[:, [1, 2], :])  # bone x trunk forward, bone x trunk up
            pick = np.argmax(np.linalg.norm(cand, axis=-1), axis=1)
            borrowed = unit(cand[np.arange(len(P)), pick])
            borrowed *= np.where(np.sum(borrowed * trunk[:, :, 0], axis=-1, keepdims=True) < 0, -1, 1)
            right = unit(hinge) * twist[:, None] + borrowed * (1 - twist[:, None])
            right = np.where(twist[:, None] > 0, right, borrowed)
            out[seg] = (frame(right=right, up=-d, keep="up"), twist)
    for side, s in (("l", -1), ("r", +1)):
        toes = (p("bigtoe_" + side) + p("smalltoe_" + side)) / 2
        out["foot_" + side] = (frame(right=s * (p("smalltoe_" + side) - p("bigtoe_" + side)), forward=toes - p("heel_" + side), keep="forward"), ones)
    return out


def fit(P):
    """Measure a dancer: the constant offset of every point in its segment's frame. Returns the skeleton dict."""
    F = camera_frames(P)
    offsets, spread = {}, {}
    for seg, (parent, origin, points) in SEGMENTS.items():
        if seg not in F:
            continue
        R, twist = F[seg]
        for name in points:
            if name == origin:
                offsets[name] = [0.0, 0.0, 0.0]
                continue
            local = np.einsum("fji,fj->fi", R, P[:, J[name]] - P[:, J[origin]])  # R^T (p - origin)
            ok = ~np.isnan(local).any(axis=1)
            limb = seg.split("_")[0] in ("upperarm", "forearm", "thigh", "shank")
            if limb:  # a limb's point sits on the bone: keep the length only, the frame's twist does not matter
                length = np.nanmedian(np.linalg.norm(local[ok], axis=1))
                offsets[name] = [0.0, 0.0, -float(length)]
                spread[name] = float(np.nanstd(np.linalg.norm(local[ok], axis=1)))
            else:
                offsets[name] = [float(x) for x in np.nanmedian(local[ok], axis=0)]
                spread[name] = float(np.sqrt(np.nanmean(np.sum((local[ok] - offsets[name]) ** 2, axis=1))))
    # left and right limbs get the same length
    for a in ("elbow", "wrist", "knee", "ankle"):
        m = (offsets[a + "_l"][2] + offsets[a + "_r"][2]) / 2
        offsets[a + "_l"][2] = offsets[a + "_r"][2] = m
    return {"joints": JOINTS, "segments": {s: {"parent": v[0], "origin": v[1], "points": v[2]} for s, v in SEGMENTS.items()},
            "offsets_m": offsets, "offset_spread_m": spread,
            "frames": "world <- segment, columns right, forward, up; all equal to the dancer's frame when standing with arms down, palms in"}


def forward(skel, root, R):
    """The 26 points from the pelvis position and the segment orientations.

    root: (frames, 3) position of the pelvis point. R: {segment: (frames, 3, 3)}; hands may be left out.
    """
    off = skel["offsets_m"]
    n = len(root)
    P = np.full((n, len(JOINTS), 3), np.nan)
    P[:, J["pelvis"]] = root
    for seg in ORDER:
        parent, origin, points = SEGMENTS[seg]
        if seg not in R:
            continue
        for name in points:
            if name != origin:
                P[:, J[name]] = P[:, J[origin]] + np.einsum("fij,j->fi", R[seg], np.array(off[name]))
    return P


def load_points(folder):
    z = np.load(os.path.join(folder, "points3d_world.npz"), allow_pickle=False)
    names = [str(x) for x in z["joint_names"]]
    if names != JOINTS:
        raise SystemExit("joint list differs from the 26 this code expects: %s" % names)
    return z["body"].astype(float), float(z["fps"])


def report_fit(skel, P):
    F = camera_frames(P)
    Q = forward(skel, P[:, J["pelvis"]], {s: F[s][0] for s in F})
    err = np.linalg.norm(Q - P, axis=2)
    print("skeleton rebuilt from the camera orientations, distance to the camera points (cm): median, 95%")
    for name in JOINTS:
        e = err[:, J[name]]
        e = e[~np.isnan(e)]
        if len(e):
            print("  %-11s %5.1f %5.1f" % (name, 100 * np.median(e), 100 * np.percentile(e, 95)))
    e = err[~np.isnan(err)]
    print("  all         %5.1f %5.1f" % (100 * np.median(e), 100 * np.percentile(e, 95)))
    print("lengths (cm): " + ", ".join("%s %.1f" % (k, -100 * skel["offsets_m"][k + "_l"][2]) for k in ("elbow", "wrist", "knee", "ankle"))
          + "  (upper arm, forearm, thigh, shank)")
    for limb, (upper, lower, *_rest) in LIMBS.items():
        print("  %s twist seen by the cameras in %.0f%% of frames" % (limb, 100 * np.mean(F[upper][1] > 0.5)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit", help="measure the dancer in a camera take and write the skeleton")
    f.add_argument("take")
    f.add_argument("-o", "--out", default="")
    a = ap.parse_args()
    if a.cmd == "fit":
        P, fps = load_points(a.take)
        skel = fit(P)
        skel["source"] = os.path.basename(os.path.normpath(a.take))
        out = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "dancers", skel["source"] + ".json")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        json.dump(skel, open(out, "w"), indent=1)
        print("wrote", out, "from", len(P), "frames at", fps, "fps")
        report_fit(skel, P)


if __name__ == "__main__":
    main()
