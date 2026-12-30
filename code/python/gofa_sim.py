"""GoFa drawing simulator (numpy for the maths, PyVista for the 3D window).

    python code/python/gofa_sim.py                        open the window
    python code/python/gofa_sim.py --path my_path.csv     another t,x,y file
    python code/python/gofa_sim.py --surface estimate     the MATLAB guess surface
    python code/python/gofa_sim.py --check                print checks, no window

Keys: space play/pause, h home. Mouse: rotate, scroll to zoom.

Robot geometry comes from gofa.urdf and joint limits from run_pipeline.m.

Writing surface "cell" (default) comes from the robot backup of 2024-08-27:
work object wobj_penVBOT, where the taught letters touch at z = -3.5 mm.
It is NOT a fresh measurement: touch the four corners in the lab first.
Surface "estimate" is the guess in code/problem1/writing_surface.m.
"""
import argparse
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
URDF = REPO / "extracted" / "gofa_urdf" / "gofa" / "gofa.urdf"
LIMITS = np.array([[-3.14159, 3.14159], [-2.79253, 2.79253], [-1.48353, 4.71239],
                   [-3.14159, 3.14159], [-2.09440, 2.09440], [-3.14159, 3.14159]])
DOWN = np.array([0.0, 0.0, -1.0])


def _quat(w, x, y, z):
    w, x, y, z = np.array([w, x, y, z]) / np.linalg.norm([w, x, y, z])
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


# (centre of the path in the base frame [m], rotation whose z axis is the surface normal)
_WOBJ_R = _quat(0.9999749, 0.004854716, -0.004495756, 0.002523154)
_WOBJ_O = np.array([47.95891, 349.606, 372.3747]) / 1000
SURFACES = {
    # 149, 99 mm puts the path on the positive side of the work object, like the taught letters
    "cell": (_WOBJ_O + _WOBJ_R @ np.array([0.149, 0.099, -0.0035]), _WOBJ_R),
    "estimate": (np.array([0.55, 0.0, -0.10]), np.eye(3)),
}


def _rpy(r, p, y):
    c, s = np.cos, np.sin
    rx = np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]])
    ry = np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]])
    rz = np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def _load_joints():
    joints = []
    for j in ET.parse(URDF).getroot().findall("joint"):
        o = j.find("origin")
        t = np.eye(4)
        t[:3, :3] = _rpy(*map(float, o.get("rpy").split()))
        t[:3, 3] = [float(v) for v in o.get("xyz").split()]
        joints.append((t, j.get("type") == "revolute"))
    return joints


JOINTS = _load_joints()


def fk(q):
    """Pen pose plus the base-to-pen list of link points and the joint frames."""
    t, i = np.eye(4), 0
    points, frames = [t[:3, 3].copy()], []
    for offset, moving in JOINTS:
        t = t @ offset
        if moving:
            frames.append((t[:3, 3].copy(), t[:3, 2].copy()))
            c, s = np.cos(q[i]), np.sin(q[i])
            rot = np.eye(4)
            rot[:2, :2] = [[c, -s], [s, c]]
            t = t @ rot
            i += 1
        points.append(t[:3, 3].copy())
    return t, np.array(points), frames


def link_visuals():
    """(STL file, colour) per link, in the same order as link_poses."""
    out = []
    for link in ET.parse(URDF).getroot().findall("link"):
        vis = link.find("visual")
        name = vis.find("geometry/mesh").get("filename")
        colour = [float(c) for c in vis.find("material/color").get("rgba").split()][:3]
        out.append((URDF.parent / name, colour))
    return out


def link_poses(q):
    """4x4 pose of every link, base first, pen last."""
    t, i = np.eye(4), 0
    poses = [t]
    for offset, moving in JOINTS:
        t = t @ offset
        if moving:
            c, s = np.cos(q[i]), np.sin(q[i])
            rot = np.eye(4)
            rot[:2, :2] = [[c, -s], [s, c]]
            t = t @ rot
            i += 1
        poses.append(t)
    return poses


def ik(target, q0, down=DOWN, iters=300, tol=1e-6):
    """Damped least squares: pen tip at target, pen along `down`, spin free."""
    q = np.array(q0, float)
    for _ in range(iters):
        t, _, frames = fk(q)
        p, z = t[:3, 3], t[:3, 2]
        ep, er = target - p, np.cross(z, down)
        if np.linalg.norm(ep) < tol and np.linalg.norm(er) < tol and z @ down > 0:
            break
        jp = np.array([np.cross(a, p - o) for o, a in frames]).T
        jw = np.array([a for _, a in frames]).T
        # only tilt matters, so drop the rotation about the pen axis
        jw = (np.eye(3) - np.outer(z, z)) @ jw
        j = np.vstack([jp, jw])
        e = np.concatenate([ep, er])
        dq = j.T @ np.linalg.solve(j @ j.T + 1e-4 * np.eye(6), e)
        dq *= min(1.0, 0.2 / (np.abs(dq).max() + 1e-12))
        q = np.clip(q + dq, LIMITS[:, 0], LIMITS[:, 1])
    t = fk(q)[0]
    tilt = np.degrees(np.arccos(np.clip(t[:3, 2] @ down, -1, 1)))
    return q, np.linalg.norm(target - t[:3, 3]), tilt


def load_path(file):
    data = np.genfromtxt(file, delimiter=",", names=True)
    return data["t"], data["x"], data["y"]


def smooth(q_from, q_to, n=100):
    s = np.linspace(0, 1, n)[:, None]
    s = s**3 * (10 - 15 * s + 6 * s**2)
    return q_from + s * (np.asarray(q_to) - q_from)


def plan(file, surface="cell", lead=2.0):
    """Home -> draw the path -> home. Returns a dict of arrays."""
    t, x, y = load_path(file)
    origin, rot = SURFACES[surface]
    down = -rot[:, 2]
    targets = origin + np.c_[x, y] @ rot[:, :2].T
    q, err, tilt = np.zeros(6), [], []
    for _ in range(4):  # the first point starts far away, give it extra tries
        q = ik(targets[0], q, down)[0]
    drawn = []
    for target in targets:
        q, e, a = ik(target, q, down)
        drawn.append(q)
        err.append(e)
        tilt.append(a)
    drawn = np.array(drawn)
    home = np.zeros(6)
    n = 100
    q_all = np.vstack([smooth(home, drawn[0], n)[:-1], drawn, smooth(drawn[-1], home, n)[1:]])
    t_all = np.concatenate([np.linspace(t[0] - lead, t[0], n)[:-1], t,
                            np.linspace(t[-1], t[-1] + lead, n)[1:]])
    height = np.array([(fk(a)[0][:3, 3] - origin) @ rot[:, 2] for a in q_all])
    return dict(t=t_all, q=q_all, targets=targets, err=np.array(err), tilt=np.array(tilt),
                draw=slice(n - 1, n - 1 + len(t)), origin=origin, rot=rot, down=down,
                lowest=height.min())


def report(p):
    speed = np.degrees(np.abs(np.diff(p["q"], axis=0) / np.diff(p["t"])[:, None])).max(0)
    q = p["q"][p["draw"]]
    margin = np.degrees(np.minimum(q - LIMITS[:, 0], LIMITS[:, 1] - q)).min(0)
    lines = [f"points drawn      : {len(p['err'])}",
             f"max pen error     : {p['err'].max() * 1000:.3f} mm",
             f"max pen tilt      : {p['tilt'].max():.3f} deg",
             "max speed deg/s   : " + " ".join(f"{v:.0f}" for v in speed),
             "limit margin deg  : " + " ".join(f"{v:.1f}" for v in margin),
             f"lowest pen height : {p['lowest'] * 1000:+.2f} mm from the surface"]
    ok = p["err"].max() < 1e-3 and p["tilt"].max() < 0.5 and p["lowest"] > -1e-3
    at_limit = [f"q{i + 1}" for i, m in enumerate(margin) if m < 1]
    if at_limit:
        lines.append("WARNING at joint limit: " + ", ".join(at_limit))
    lines.append("RESULT: " + ("PASS" if ok else "FAIL") + " (error < 1 mm, tilt < 0.5 deg, pen never below surface)")
    return "\n".join(lines), ok


class Viewer:
    def __init__(self, p, pv, off_screen=False):
        self.p, self.pv, self.playing, self.last = p, pv, False, 0.0
        self.q = p["q"][0].copy()
        self.pens = np.array([fk(q)[0][:3, 3] for q in p["q"]])
        pl = self.pl = pv.Plotter(window_size=(1400, 900), title="GoFa simulator",
                                  off_screen=off_screen)
        pl.set_background("white", top="lightsteelblue")

        self.links = []
        for file, colour in link_visuals():  # full-resolution STL files
            mesh = pv.read(file)
            self.links.append(pl.add_mesh(mesh, color=colour, specular=0.3, specular_power=15))

        origin, rot = p["origin"], p["rot"]
        paper = pv.Plane(center=(0, 0, -0.001), i_size=0.297, j_size=0.21)  # A4, 1 mm under
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = rot, origin
        paper.transform(pose, inplace=True)
        pl.add_mesh(paper, color="ivory", show_edges=True)
        pl.add_mesh(pv.lines_from_points(p["targets"]), color="dodgerblue", line_width=6)
        self.ink = pv.PolyData(np.vstack([self.pens[0], self.pens[0]]), lines=[2, 0, 1])
        pl.add_mesh(self.ink, color="black", line_width=3)
        pl.add_mesh(pv.Plane(i_size=1.6, j_size=1.6, i_resolution=16, j_resolution=16),
                    style="wireframe", color="silver")
        pl.add_axes(viewport=(0.84, 0.0, 1.0, 0.2))

        def slider(callback, lo, hi, value, title, x0, x1, y, fmt):
            return pl.add_slider_widget(callback, (lo, hi), value=value, title=title,
                                        pointa=(x0, y), pointb=(x1, y), style="modern",
                                        interaction_event="always", fmt=fmt,
                                        title_height=0.018, slider_width=0.02,
                                        tube_width=0.004)

        self.ready = False
        self.joint = [slider(lambda v, k=k: self.on_joint(k, v), *np.degrees(LIMITS[k]), 0.0,
                             f"joint {k + 1} (deg)", 0.77, 0.97, 0.90 - 0.11 * k, "%.1f")
                      for k in range(6)]
        mid = p["targets"][0]
        self.jog = [slider(lambda v, k=k: self.on_jog(k, v), mid[k] - span, mid[k] + span,
                           mid[k], f"pen {name} (m)", 0.03, 0.23, 0.56 - 0.11 * k, "%.3f")
                    for k, (name, span) in enumerate(zip("xyz", (0.2, 0.2, 0.15)))]
        self.speed = slider(lambda v: None, 0.1, 4.0, 1.0, "speed", 0.03, 0.23, 0.14, "%.1f")
        self.time = slider(self.on_time, p["t"][0], p["t"][-1], p["t"][0], "time (s)",
                           0.32, 0.70, 0.09, "%.2f")

        self.button = pl.add_checkbox_button_widget(self.set_playing, position=(455, 15), size=36,
                                                    color_on="seagreen")
        pl.add_text("play / pause (space)", position=(500, 20), font_size=10, color="black")
        self.home = pl.add_checkbox_button_widget(lambda _: self.go_home(), position=(740, 15),
                                                  size=36, color_on="gray", color_off="gray")
        pl.add_text("home (h)", position=(785, 20), font_size=10, color="black")
        pl.add_key_event("space", lambda: self.set_playing(not self.playing))
        pl.add_key_event("h", self.go_home)

        pl.camera_position = [(1.55, -0.75, 1.15), (0.12, 0.22, 0.37), (0, 0, 1)]
        self.ready = True
        self.draw(ink=0)

    def run(self):
        """Open the window and block until it is closed."""
        # a timer made before the window exists never fires, so open the window first
        self.pl.show(interactive_update=True, auto_close=False)
        interactor = self.pl.iren.interactor
        interactor.AddObserver("TimerEvent", self.tick)
        interactor.CreateRepeatingTimer(30)
        interactor.Start()
        self.pl.close()

    def draw(self, ink=None, skip=None):
        for actor, pose in zip(self.links, link_poses(self.q)):
            actor.user_matrix = pose
        d = self.p["draw"]
        if ink is not None:
            line = self.pens[d.start:max(d.start, min(ink, d.stop))]
            if len(line) < 2:
                line = np.vstack([self.pens[d.start]] * 2)
            self.ink.copy_from(self.pv.lines_from_points(line))
        t = fk(self.q)[0]
        pen = t[:3, 3]
        tilt = np.degrees(np.arccos(np.clip(t[:3, 2] @ self.p["down"], -1, 1)))
        height = (pen - self.p["origin"]) @ self.p["rot"][:, 2] * 1000
        near = [f"q{k + 1}" for k in range(6)
                if np.degrees(min(self.q[k] - LIMITS[k, 0], LIMITS[k, 1] - self.q[k])) < 1]
        self.pl.add_text(f"pen  x {pen[0]:+.3f}  y {pen[1]:+.3f}  z {pen[2]:+.3f} m\n"
                         f"tilt from surface normal {tilt:6.2f} deg\n"
                         f"height above surface {height:+8.1f} mm\n"
                         + (f"AT LIMIT: {' '.join(near)}" if near else "joints within limits"),
                         position="upper_left", font_size=10, color="black", font="courier",
                         name="info")
        # keep the sliders in step (SetValue does not fire their callbacks)
        for k, s in enumerate(self.joint):
            if s is not skip:
                s.GetRepresentation().SetValue(np.degrees(self.q[k]))
        for k, s in enumerate(self.jog):
            if s is not skip:
                s.GetRepresentation().SetValue(pen[k])

    def set_playing(self, on):
        if not self.ready:
            return
        self.playing, self.last = bool(on), time.perf_counter()
        self.button.GetRepresentation().SetState(int(self.playing))
        if on and self.time.GetRepresentation().GetValue() >= self.p["t"][-1] - 1e-3:
            self.seek(self.p["t"][0])

    def seek(self, value):
        self.time.GetRepresentation().SetValue(value)
        i = min(np.searchsorted(self.p["t"], value), len(self.p["t"]) - 1)
        self.q = self.p["q"][i].copy()
        self.draw(ink=i + 1)

    def tick(self, *_):
        if not self.playing:
            return
        elapsed, self.last = time.perf_counter() - self.last, time.perf_counter()
        now = self.time.GetRepresentation().GetValue() + min(elapsed, 0.5) * \
            self.speed.GetRepresentation().GetValue()
        self.seek(min(now, self.p["t"][-1]))
        if now >= self.p["t"][-1]:
            self.set_playing(False)
        self.pl.render()

    def on_time(self, value):
        if self.ready:
            self.seek(value)

    def on_joint(self, k, value):
        if not self.ready:
            return
        self.set_playing(False)
        self.q[k] = np.radians(value)
        self.draw(skip=self.joint[k])

    def on_jog(self, k, value):
        if not self.ready:
            return
        self.set_playing(False)
        target = fk(self.q)[0][:3, 3].copy()
        target[k] = value
        self.q = ik(target, self.q, self.p["down"], iters=60, tol=1e-5)[0]
        self.draw(skip=self.jog[k])

    def go_home(self):
        if not self.ready:
            return
        self.set_playing(False)
        self.seek(self.p["t"][0])
        self.q = np.zeros(6)
        self.draw(ink=0)
        self.home.GetRepresentation().SetState(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--path", default=str(REPO / "data" / "path.csv"))
    ap.add_argument("--surface", choices=SURFACES, default="cell")
    ap.add_argument("--check", action="store_true", help="print checks without a window")
    args = ap.parse_args()
    print(f"planning {args.path} on the {args.surface} surface ...")
    p = plan(args.path, args.surface)
    text, ok = report(p)
    print(text)
    if args.check:
        sys.exit(0 if ok else 1)
    import pyvista as pv
    viewer = Viewer(p, pv)
    viewer.run()


if __name__ == "__main__":
    main()
