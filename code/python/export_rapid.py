#!/usr/bin/env python3
"""Path CSV (t,x,y; s, m; origin = centre of landscape A4) -> RAPID MoveAbsJ module.

ABB GoFa CRB 15000-5/0.95, OmniCore RobotControl 7.12, task T_ROB1. numpy only.

    python export_rapid.py test_trajectory.csv [--corners corners.csv]

No module is written unless every check passes.
"""
import argparse
import csv
import datetime
import re
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]

# ---------------------------------------------------------------- robot model
# (translation before the joint, rotation axis of the joint); mm
CHAIN = [((0, 0, 0), 2), ((0, 0, 265), 1), ((0, 0, 444), 1),
         ((0, 0, 110), 0), ((470, 0, 0), 1), ((101, 0, 80), 0)]
R0 = np.array([[0., 0, 1], [0, 1, 0], [-1, 0, 0]])
Q_MIN = np.array([-180., -180, -225, -180, -180, -270])
Q_MAX = np.array([180., 180, 85, 180, 180, 270])
SEED = np.array([64.4, -21.5, 46.2, 121.0, 39.0, -219.2])  # robconf [0,1,-3,0]

TOOL_POS = np.array([0., 152.0, 98.5])
TOOL_QUAT = [0.707106781, -0.707106781, 0.0, 0.0]
PEN_QUAT = [0.0, 0.998232, 0.059439, 0.0]  # TCP orientation in surface frame

WOBJ_POS = np.array([47.95891, 349.606, 372.3747])
WOBJ_QUAT = [0.9999749, 0.004854716, -0.004495756, 0.002523154]
CENTRE_IN_WOBJ = np.array([148.5, 105.0, -3.5])

A4_X, A4_Y = 297.0, 210.0
LIMIT_MARGIN = 5.0
MAX_STEP = 10.0
MAX_SPEED = 100.0
MAX_MID_DEV = 0.3
MIN_GAP = 1.0
MIN_SEG_T = 0.02


def q2r(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def r2q(R):
    K = np.array([
        [R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0],
        [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
        [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3.0
    _, v = np.linalg.eigh(K)  # uses the lower triangle
    q = v[[3, 0, 1, 2], -1]
    return -q if q[0] < 0 else q


def rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    i, j = (axis + 1) % 3, (axis + 2) % 3
    R = np.eye(3)
    R[i, i] = R[j, j] = c
    R[j, i], R[i, j] = s, -s
    return R


def fk(q_deg):
    """tool0 pose, plus each joint's origin and axis in the base frame."""
    p, R = np.zeros(3), np.eye(3)
    origins, axes = [], []
    for (d, ax), a in zip(CHAIN, np.radians(q_deg)):
        p = p + R @ np.array(d, float)
        origins.append(p)
        axes.append(R[:, ax].copy())
        R = R @ rot(ax, a)
    return p, R @ R0, origins, axes


def fk_tcp(q_deg):
    p, R, origins, axes = fk(q_deg)
    return p + R @ TOOL_POS, R @ q2r(TOOL_QUAT), origins, axes


def rotvec(R):
    """Rotation vector of R."""
    q = r2q(R)
    n = np.linalg.norm(q[1:])
    return np.zeros(3) if n < 1e-15 else q[1:] / n * 2 * np.arctan2(n, q[0])


def ik(p_des, R_des, q0):
    """Damped least squares on the TCP pose. Never wraps angles.
    Returns q (deg), position error (mm), orientation error (deg)."""
    W = 500.0  # mm per rad, to balance rotation against position
    q = np.array(q0, float)

    def error(qq):
        p, R, o, z = fk_tcp(qq)
        return np.r_[p_des - p, W * rotvec(R_des @ R.T)], p, o, z

    e, p, o, z = error(q)
    lam = 10.0
    for _ in range(200):
        if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) / W < 1e-8:
            break
        J = np.array([np.r_[np.cross(z[i], p - o[i]), W * z[i]] for i in range(6)]).T
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        dq *= min(1.0, 0.2 / max(np.abs(dq).max(), 1e-12))
        q_new = q + np.degrees(dq)
        e_new, p_new, o_new, z_new = error(q_new)
        if np.linalg.norm(e_new) < np.linalg.norm(e):
            q, e, p, o, z = q_new, e_new, p_new, o_new, z_new
            lam = max(lam * 0.3, 1e-3)
        else:
            lam *= 5.0
            if lam > 1e7:
                break
    return q, np.linalg.norm(e[:3]), np.degrees(np.linalg.norm(e[3:]) / W)


def self_test():
    p, R, _, _ = fk([0, 0, 0, 0, 30, 0])
    q = r2q(R)
    if (np.linalg.norm(p - [597.47, 0, 837.78]) > 0.01
            or np.abs(q - [0.5, 0, 0.866025, 0]).max() > 1e-5):
        sys.exit(f"SELF-TEST FAILED: tool0 {p}, quaternion {q}. Aborting.")
    print(f"Self-test FK: OK (tool0 {np.round(p, 2).tolist()})")


# ---------------------------------------------------------------- surface
def default_surface():
    R = q2r(WOBJ_QUAT)
    return WOBJ_POS + R @ CENTRE_IN_WOBJ, R


def corner_surface(path):
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = {int(float(r["corner"])): r for r in
                ({k.strip(): v for k, v in row.items() if k} for row in csv.DictReader(f))}
    if sorted(rows) != [1, 2, 3, 4]:
        sys.exit("corners file must have exactly corners 1,2,3,4")
    P = np.array([[float(rows[i][k]) for k in "xyz"] for i in (1, 2, 3, 4)])
    mean = P.mean(axis=0)
    n = np.linalg.svd(P - mean)[2][-1]
    if n[2] < 0:
        n = -n
    res = (P - mean) @ n
    Pp = P - np.outer(res, n)
    x = (Pp[1] - Pp[0]) + (Pp[2] - Pp[3])
    x -= n * (x @ n)
    x /= np.linalg.norm(x)
    y = np.cross(n, x)
    if y @ ((Pp[3] - Pp[0]) + (Pp[2] - Pp[1])) <= 0:
        sys.exit("corners are in the wrong order (need 1=(-x,-y), 2=(+x,-y), "
                 "3=(+x,+y), 4=(-x,+y), seen from above)")
    origin = Pp.mean(axis=0)

    print(f"Corner calibration from {path}:")
    warn = False
    for a, b, nominal in ((0, 1, A4_X), (1, 2, A4_Y), (2, 3, A4_X), (3, 0, A4_Y)):
        L = np.linalg.norm(P[b] - P[a])
        print(f"  edge {a + 1}->{b + 1}: {L:.2f} mm (nominal {nominal:.0f})")
        warn |= abs(L - nominal) > 5
    flat = np.abs(res).max()
    print(f"  flatness residual (max from fitted plane): {flat:.3f} mm")
    print(f"  centre {np.round(origin, 2).tolist()}, normal {np.round(n, 5).tolist()}")
    if flat > 2:
        print("  WARNING: flatness > 2 mm, check the corner teaching")
    if warn:
        print("  WARNING: an edge is more than 5 mm off 297 x 210")
    # Informative only: does the recorded joint data agree with the recorded xyz?
    try:
        d = [np.linalg.norm(fk_tcp([float(rows[i][f"j{k}"]) for k in range(1, 7)])[0] - P[i - 1])
             for i in (1, 2, 3, 4)]
        print(f"  FK(tPen) at corner joints vs corner xyz: max {max(d):.2f} mm")
        if max(d) > 2:
            print("  WARNING: corner xyz and joints disagree (was tPen / wobj0 active?)")
    except (KeyError, TypeError, ValueError):
        print("  (no usable joint columns, FK cross-check skipped)")
    return origin, np.column_stack([x, y, n])


# ---------------------------------------------------------------- path
def read_path(path):
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = [{k.strip().lower(): v for k, v in r.items() if k} for r in csv.DictReader(f)]
    try:
        a = np.array([[float(r[k]) for k in ("t", "x", "y")] for r in rows])
    except (KeyError, TypeError, ValueError) as e:
        sys.exit(f"bad path CSV (need numeric columns t,x,y): {e}")
    if len(a) < 2 or not np.isfinite(a).all():
        sys.exit("path CSV needs at least two finite rows")
    t, xy = a[:, 0] - a[0, 0], a[:, 1:] * 1000.0
    if (np.diff(t) < 0).any():
        sys.exit("timestamps go backwards")
    keep = [0]
    for i in range(1, len(t)):
        if np.linalg.norm(xy[i] - xy[keep[-1]]) > 0.01:
            keep.append(i)
    if len(keep) < 2:
        sys.exit("path has no length")
    tk = t[keep].copy()
    tk[-1] = t[-1]
    return tk, xy[keep], xy


def line_segments(xy, s):
    """Flag segments that belong to a straight run (>= 4 points, >= 20 mm)."""
    n = len(xy)
    straight = np.zeros(n - 1, bool)
    i = 0
    while i < n - 1:
        j = i + 1
        while j + 1 < n:
            c = xy[j + 1] - xy[i]
            L = np.linalg.norm(c)
            if L < 1e-9:
                break
            u = c / L
            d = xy[i:j + 2] - xy[i]
            if (np.abs(u[0] * d[:, 1] - u[1] * d[:, 0]).max() > 0.02
                    or (np.diff(d @ u) <= 0).any()):
                break
            j += 1
        if j - i >= 3 and s[j] - s[i] >= 20:
            straight[i:j] = True
            i = j
        else:
            i += 1
    return straight


def cubic_spline(s, y, d0, d1):
    """Second derivatives of a cubic spline; d0/d1 = end slope, or None for natural."""
    n = len(s)
    h = np.diff(s)
    slope = np.diff(y, axis=0) / h[:, None]
    A, b = np.zeros((n, n)), np.zeros((n, 2))
    for i in range(1, n - 1):
        A[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
        b[i] = 6 * (slope[i] - slope[i - 1])
    if d0 is None:
        A[0, 0] = 1
    else:
        A[0, 0:2] = 2 * h[0], h[0]
        b[0] = 6 * (slope[0] - d0)
    if d1 is None:
        A[-1, -1] = 1
    else:
        A[-1, -2:] = h[-1], 2 * h[-1]
        b[-1] = 6 * (d1 - slope[-1])
    return np.linalg.solve(A, b)


def smooth_pieces(xy):
    """Dense samples of the smooth curve, split at sharp corners (> 45 deg).
    Returns [(s_dense, xy_dense)], knot arc lengths (chord) of the input."""
    chord = np.diff(xy, axis=0)
    h = np.linalg.norm(chord, axis=1)
    u = chord / h[:, None]
    s = np.r_[0, np.cumsum(h)]
    straight = line_segments(xy, s)
    sharp = [i for i in range(1, len(xy) - 1) if u[i - 1] @ u[i] < np.cos(np.radians(45))]
    cuts = [0] + sharp + [len(xy) - 1]
    pieces = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        S, X = [], []
        i = a
        while i < b:
            j = i + 1
            while j < b and straight[j] == straight[i]:
                j += 1
            if straight[i]:
                M = np.zeros((j - i + 1, 2))
            else:  # curve: tangent to any straight run it joins
                d0 = u[i - 1] if i > a and straight[i - 1] else None
                d1 = u[j] if j < b and straight[j] else None
                M = cubic_spline(s[i:j + 1], xy[i:j + 1], d0, d1)
            for k in range(i, j):
                m = max(2, int(np.ceil(h[k] / 0.1)))
                w = np.arange(m) / m
                A, B = 1 - w, w
                pts = (np.outer(A, xy[k]) + np.outer(B, xy[k + 1])
                       + (np.outer(A ** 3 - A, M[k - i]) + np.outer(B ** 3 - B, M[k - i + 1]))
                       * h[k] ** 2 / 6)
                S.append(s[k] + w * h[k])
                X.append(pts)
            i = j
        pieces.append((np.r_[np.concatenate(S), s[b]], np.vstack([np.concatenate(X), xy[b]])))
    return pieces, s


def pchip(x, y, xq):
    """Monotone cubic interpolation (keeps time non-decreasing)."""
    h = np.diff(x)
    d = np.diff(y) / h
    m = np.r_[d[0], np.zeros(len(x) - 2), d[-1]]
    for i in range(1, len(x) - 1):
        if d[i - 1] * d[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    k = np.clip(np.searchsorted(x, xq, side="right") - 1, 0, len(h) - 1)
    r = (xq - x[k]) / h[k]
    return ((2 * r ** 3 - 3 * r ** 2 + 1) * y[k] + (r ** 3 - 2 * r ** 2 + r) * h[k] * m[k]
            + (3 * r ** 2 - 2 * r ** 3) * y[k + 1] + (r ** 3 - r ** 2) * h[k] * m[k + 1])


def resample(t, xy, spacing):
    """Waypoints at most `spacing` apart in arc length, their times, the dense
    curve and each waypoint's index in it."""
    pieces, s_knots = smooth_pieces(xy)
    dense, dense_s, way = [], [], []
    offset = 0
    for S, X in pieces:
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(X, axis=0), axis=1))]
        L = arc[-1]
        n = max(1, min(int(np.ceil(L / spacing - 1e-9)), int(L // MIN_GAP)))
        # interpolate exactly onto the requested arc positions
        target = np.linspace(0, L, n + 1)
        merged = np.union1d(arc, target)
        Xm = np.column_stack([np.interp(merged, arc, X[:, k]) for k in (0, 1)])
        Sm = np.interp(merged, arc, S)
        idx = np.searchsorted(merged, target)
        way += [offset + i for i in idx[:-1]]
        dense.append(Xm[:-1])
        dense_s.append(Sm[:-1])
        offset += len(Xm) - 1
    way.append(offset)
    D = np.vstack(dense + [pieces[-1][1][-1:]])
    DS = np.r_[np.concatenate(dense_s), pieces[-1][0][-1]]
    keep = [way[0]]
    for i in way[1:-1]:
        if np.linalg.norm(D[i] - D[keep[-1]]) >= MIN_GAP - 1e-6:
            keep.append(i)
    keep.append(way[-1])
    keep = np.array(keep)
    return D[keep], pchip(s_knots, t, DS[keep]), D, keep


def dist_to_polyline(p, V):
    a, d = V[:-1], np.diff(V, axis=0)
    w = np.clip(((p - a) * d).sum(axis=1) / np.maximum((d * d).sum(axis=1), 1e-18), 0, 1)
    return np.linalg.norm(a + w[:, None] * d - p, axis=1).min()


# ---------------------------------------------------------------- RAPID
def clean_name(prefix, stem):
    return (prefix + re.sub(r"[^A-Za-z0-9_]", "_", stem))[:32]


def fmt(v):
    return f"{v:.4f}"


def jtarget(q):
    return f"[[{','.join(map(fmt, q))}],[9E9,9E9,9E9,9E9,9E9,9E9]]"


def rapid_module(mod, proc, header, Q, T, via, hov0, hov1, calibrated):
    n = len(Q)
    L = [f"MODULE {mod}"]
    L += ["    ! " + h.encode("ascii", "replace").decode()[:120] for h in header]
    L += ["",
          "    LOCAL PERS tooldata tPen:=[TRUE,[[0,152,98.5],[0.707106781,-0.707106781,0,0]],",
          "        [1,[0,0,1],[1,0,0,0],0,0,0]];", "",
          "    ! Joint angles in degrees, one row per point",
          f"    LOCAL CONST num nJoint{{{n},6}}:=["]
    L += [f"        [{','.join(map(fmt, q))}]{',' if i < n - 1 else ''}" for i, q in enumerate(Q)]
    L += ["    ];", "", "    ! Time in seconds to reach each point (entry 1 unused)",
          f"    LOCAL CONST num nTime{{{n}}}:=["]
    L += [f"        {fmt(v)}{',' if i < n - 1 else ''}" for i, v in enumerate(T)]
    L += ["    ];", "",
          f"    LOCAL CONST jointtarget jVia:={jtarget(via)};",
          f"    LOCAL CONST jointtarget jHovStart:={jtarget(hov0)};",
          f"    LOCAL CONST jointtarget jHovEnd:={jtarget(hov1)};", "",
          f"    PROC {proc}()",
          "        VAR jointtarget jt:=[[0,0,0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];",
          "        VAR num nKey:=0;", "",
          "        TPErase;",
          f'        TPWrite "{proc}: {n} points";']
    if not calibrated:
        L += ['        TPWrite "WARNING: drawing surface is NOT CALIBRATED";']
    L += ["        IF RobOS() THEN",
          '            TPWrite "Robot first moves to a point 250 mm above the sheet.";',
          '            TPReadFK nKey,"Start drawing?",stEmpty,stEmpty,stEmpty,"Start","Cancel";',
          "            IF nKey<>4 RETURN;",
          "        ENDIF", "",
          "        MoveAbsJ jVia\\NoEOffs,v100,fine,tPen;",
          "        MoveAbsJ jHovStart\\NoEOffs,v100,fine,tPen;",
          "        jt.robax:=[nJoint{1,1},nJoint{1,2},nJoint{1,3},nJoint{1,4},nJoint{1,5},nJoint{1,6}];",
          "        MoveAbsJ jt\\NoEOffs,v10,fine,tPen;",
          f"        FOR i FROM 2 TO {n} DO",
          "            jt.robax:=[nJoint{i,1},nJoint{i,2},nJoint{i,3},nJoint{i,4},nJoint{i,5},nJoint{i,6}];",
          f"            IF i<{n} THEN",
          "                MoveAbsJ jt\\NoEOffs,v100\\T:=nTime{i},z1,tPen;",
          "            ELSE",
          "                MoveAbsJ jt\\NoEOffs,v100\\T:=nTime{i},fine,tPen;",
          "            ENDIF",
          "        ENDFOR",
          "        MoveAbsJ jHovEnd\\NoEOffs,v20,fine,tPen;",
          "        MoveAbsJ jVia\\NoEOffs,v100,fine,tPen;",
          "    ENDPROC",
          "ENDMODULE", ""]
    return "\n".join(L)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path)
    ap.add_argument("--corners", type=Path)
    ap.add_argument("--spacing", type=float, default=4.0, help="max point spacing, mm")
    ap.add_argument("--time-scale", type=float, default=3.0, help="3 = three times slower")
    ap.add_argument("--press", type=float, default=0.0, help="mm into the sheet, -20..2")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--module", help="RAPID module name (default Draw_<csv name>)")
    ap.add_argument("--proc", help="RAPID routine name (default run_<csv name>)")
    args = ap.parse_args()
    if not -20 <= args.press <= 2:
        ap.error("--press must be within -20..2 mm")
    if not args.spacing >= MIN_GAP:
        ap.error("--spacing must be at least 1 mm")
    if not args.time_scale > 0:
        ap.error("--time-scale must be positive")
    stem = args.csv.stem
    mod = clean_name("", args.module) if args.module else clean_name("Draw_", stem)
    proc = clean_name("", args.proc) if args.proc else clean_name("run_", stem)
    if not (mod[:1].isalpha() and proc[:1].isalpha()):
        ap.error("--module and --proc must start with a letter")
    if mod.lower() == proc.lower():  # RAPID ignores case: "Module name ... ambiguous"
        ap.error(f"module {mod} and routine {proc} are the same name in RAPID; "
                 f"try --module {mod[:30]}_m")

    self_test()
    calibrated = args.corners is not None
    if calibrated:
        origin, Rs = corner_surface(args.corners)
    else:
        origin, Rs = default_surface()
        bar = "!" * 70
        print(f"{bar}\nWARNING: surface is NOT CALIBRATED (2024 backup work object).\n"
              f"Use --corners corners.csv before drawing on the real sheet.\n{bar}")

    t, xy, xy_raw = read_path(args.csv)
    pts, tp, dense, idx = resample(t, xy, args.spacing)
    n = len(pts)
    R_tcp = Rs @ q2r(PEN_QUAT)

    def base(p_xy, h):
        return origin + Rs @ np.array([p_xy[0], p_xy[1], h])

    z = -args.press
    errs = []

    def solve(p, q0):
        q, ep, er = ik(p, R_tcp, q0)
        errs.append((ep, er))
        return q

    via = solve(base((0, 0), 250.0), SEED)
    hov0 = solve(base(pts[0], 50.0), via)
    Q, q = [], hov0
    for p in pts:
        q = solve(base(p, z), q)
        Q.append(q)
    Q = np.array(Q)
    hov1 = solve(base(pts[-1], 50.0), Q[-1])
    Qw = np.round(Q, 4)  # exactly what is written

    T = np.r_[MIN_SEG_T, np.maximum(np.round(np.diff(tp) * args.time_scale, 4), MIN_SEG_T)]

    ep, er = np.max(errs, axis=0)
    allq = np.vstack([via, hov0, Qw, hov1])
    margin = np.minimum(allq - Q_MIN, Q_MAX - allq).min(axis=0)
    step = np.abs(np.diff(Qw, axis=0))
    speed = step / T[1:, None]
    everything = np.vstack([xy_raw, dense])
    ax, ay = np.abs(everything).max(axis=0)
    mid = 0.0
    for i in range(n - 1):
        p = Rs.T @ (fk_tcp((Qw[i] + Qw[i + 1]) / 2)[0] - origin) - [0, 0, z]
        seg = dense[idx[i]:idx[i + 1] + 1]
        mid = max(mid, dist_to_polyline(p, np.column_stack([seg, np.zeros(len(seg))])))
    gap = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    length = np.linalg.norm(np.diff(dense, axis=0), axis=1).sum()

    print(f"\n{args.csv}: {len(xy_raw)} input rows -> {n} points, length {length:.1f} mm, "
          f"gap {gap.min():.2f}..{gap.max():.2f} mm")
    print(f"Time: CSV {t[-1]:.2f} s x {args.time_scale:g} -> segments total {T[1:].sum():.2f} s "
          f"({T[1:].min():.4f}..{T[1:].max():.4f}); press {args.press:g} mm")
    checks = [
        ("IK error", ep < 0.01 and er < 0.01, f"max {ep:.2e} mm, {er:.2e} deg"),
        ("Joint limits (5 deg margin)", margin.min() >= LIMIT_MARGIN,
         f"smallest margin per joint {np.round(margin, 1).tolist()} deg"),
        ("Joint step <= 10 deg", step.max() <= MAX_STEP, f"max {step.max():.3f} deg"),
        ("Inside 297 x 210", ax <= A4_X / 2 + 1e-6 and ay <= A4_Y / 2 + 1e-6,
         f"max |x| {ax:.2f}, max |y| {ay:.2f} mm"),
        ("Mid-segment deviation < 0.3 mm", mid < MAX_MID_DEV, f"max {mid:.4f} mm"),
        ("Joint speed < 100 deg/s", speed.max() < MAX_SPEED, f"max {speed.max():.2f} deg/s"),
    ]
    for name, ok, info in checks:
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {info}")
    print(f"  Joint range min {np.round(Qw.min(axis=0), 1).tolist()}")
    print(f"  Joint range max {np.round(Qw.max(axis=0), 1).tolist()}")
    print(f"  Approach moves, largest joint change: via->hover {np.abs(hov0 - via).max():.1f}, "
          f"hover->first {np.abs(Q[0] - hov0).max():.1f}, "
          f"last->hover {np.abs(hov1 - Q[-1]).max():.1f} deg")

    out = args.out or REPO / "rapid" / f"{mod}.modx"
    if not all(ok for _, ok, _ in checks):
        print(f"\nCHECKS FAILED: no module written (any existing {out} is from an earlier run).")
        sys.exit(1)

    header = [f"Source CSV: {args.csv.name}",
              "Surface: " + (f"calibrated from {args.corners.name}" if calibrated
                             else "NOT CALIBRATED (2024 backup work object)"),
              f"Time scale: {args.time_scale:g}",
              f"Press: {args.press:g} mm",
              f"Points: {n}",
              f"Generated: {datetime.date.today().isoformat()} by export_rapid.py"]
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(rapid_module(mod, proc, header, Qw, T, via, hov0, hov1, calibrated),
                   encoding="ascii")
    print(f"\nWrote {out}  (module {mod}, PROC {proc})")


if __name__ == "__main__":
    main()
