"""Worked inverse kinematics example: lower the pen 50 mm onto the first
point of test_trajectory.csv, printing every round. Uses export_rapid.py's
own functions and the uncalibrated 2024 paper position. Moves no robot.

    python code/python/ik_example.py
"""
import numpy as np
import export_rapid as E

origin, Rs = E.default_surface()
_, xy, _ = E.read_path(E.REPO / "test_trajectory.csv")
R_pen = Rs @ E.q2r(E.PEN_QUAT)
target = lambda h: origin + Rs @ np.array([xy[0][0], xy[0][1], h])

via, *_ = E.ik(origin + Rs @ np.array([0, 0, 250.]), R_pen, E.SEED)
q, *_ = E.ik(target(50.), R_pen, via)
goal = target(0.)
W, lam = 500.0, 10.0


def error(qq):
    p, R, o, z = E.fk_tcp(qq)
    return np.r_[goal - p, W * E.rotvec(R_pen @ R.T)], p, o, z


def show(v, d=2):
    return "[" + ", ".join(f"{x + 0:8.{d}f}" for x in v) + "]"


e, p, o, z = error(q)
print("Start joints (deg):", show(q))
print("Pen is at    (mm): ", show(p))
print("Target is at (mm): ", show(goal))
print("Error        (mm): ", show(e[:3]))
J = np.array([np.r_[np.cross(z[i], p - o[i]), z[i]] for i in range(6)]).T
print("\nJacobian at the start (rows 1-3: mm per rad, rows 4-6: rad per rad)")
for name, row in zip(("x ", "y ", "z ", "rx", "ry", "rz"), J):
    print(f"  {name} {show(row, 3)}")
print("\nround  damping  position error (mm)  angle error (deg)  biggest joint change (deg)")
print(f"{0:5d}  {'-':>7}  {np.linalg.norm(e[:3]):19.9f}  {np.degrees(np.linalg.norm(e[3:]) / W):17.9f}  -")
for k in range(1, 201):
    if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) / W < 1e-8:
        break
    J = np.array([np.r_[np.cross(z[i], p - o[i]), W * z[i]] for i in range(6)]).T
    dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
    dq *= min(1.0, 0.2 / max(np.abs(dq).max(), 1e-12))
    new = error(q + np.degrees(dq))
    used = lam
    if np.linalg.norm(new[0]) < np.linalg.norm(e):
        q, (e, p, o, z), lam, note = q + np.degrees(dq), new, max(lam * 0.3, 1e-3), ""
    else:
        lam, note = lam * 5, "  rejected"
    print(f"{k:5d}  {used:7.3f}  {np.linalg.norm(e[:3]):19.9f}  "
          f"{np.degrees(np.linalg.norm(e[3:]) / W):17.9f}  {np.degrees(np.abs(dq).max()):.6f}{note}")
print("\nFinal joints (deg):", show(q, 4))
ref, *_ = E.ik(goal, R_pen, E.ik(target(50.), R_pen, via)[0])
print("Same as export_rapid.ik:", bool(np.allclose(q, ref, atol=1e-9)))
