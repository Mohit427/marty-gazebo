#!/usr/bin/env python3
"""weigh_marty.py: work out Marty's physics numbers from his 3D parts.

    python3 tools/weigh_marty.py ~/marty-sim/data

Reads the Stonefish robot file (parts, materials, positions) and writes
config/marty_numbers.yaml. make_model.py then turns those numbers into the
Gazebo robot. Run it again only if Marty's parts change.

Axes. The 3D files use Stonefish's body axes: x right, y back, z down.
Gazebo and ROS use x forward, y left, z up. TO_ROS converts one to the other.
"""
import re
import sys
from pathlib import Path
import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation

REPO = Path(__file__).resolve().parent.parent
TO_ROS = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
WATER = 1025.0          # kg/m3, the same as Stonefish
DRAG_COEFF = 1.0        # GUESS: about right for a blunt, open frame. Fix with pool data.
PIXEL = 0.002           # metres, for the silhouettes
# ESTIMATE: added mass / own mass, from published figures for a similar open-frame
# robot, the BlueROV2 (5.5, 12.7 and 14.6 kg of added mass on an 11.5 kg robot).
ADDED_RATIO = [0.48, 1.10, 1.27]
ADDED_LIMIT = 0.85      # Gazebo Fortress goes unstable when added mass nears the real mass


def read_obj(path):
    points, faces = [], []
    for line in open(path, errors="ignore"):
        w = line.split()
        if w and w[0] == "v":
            points.append([float(x) for x in w[1:4]])
        elif w and w[0] == "f":
            i = [int(x.split("/")[0]) - 1 for x in w[1:]]
            faces += [[i[0], i[k], i[k + 1]] for k in range(1, len(i) - 1)]
    return np.array(points)[np.array(faces)]            # triangles: (n, 3 corners, xyz)


def solid(tri):
    """Volume, centre and second moments, by adding up one thin pyramid per triangle."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    s = a + b + c
    first = (v[:, None] * s / 4).sum(0)
    second = sum(np.einsum("i,ij,ik->jk", v, p, p) for p in (a, b, c, s)) / 20
    vol = v.sum()
    return (vol, first / vol, second) if vol > 0 else (-vol, first / vol, -second)


def silhouette(tris, axis):
    """Area seen along an axis, and the turning drag of that area (|arm|^3 summed)."""
    u, w = [i for i in range(3) if i != axis]
    low = tris.min((0, 1)) - PIXEL
    size = ((tris.max((0, 1)) - low) / PIXEL).astype(int) + 2
    img = Image.new("1", (int(size[u]), int(size[w])))
    draw = ImageDraw.Draw(img)
    for t in (tris - low) / PIXEL:
        draw.polygon([(p[u], p[w]) for p in t], fill=1)
    rows, cols = np.nonzero(np.array(img))
    arm = {u: cols * PIXEL + low[u], w: rows * PIXEL + low[w]}
    return len(rows) * PIXEL ** 2, {k: (abs(x) ** 3).sum() * PIXEL ** 2 for k, x in arm.items()}


def main():
    data = Path(sys.argv[1]).expanduser()
    clean = lambda f: re.sub(r"<!--.*?-->", "", (data / "scenarios" / f).read_text(), flags=re.S)
    density = {n: float(d) for n, d in reversed(re.findall(r'<material name="([^"]+)" density="([^"]+)"', clean("new_auv.scn")))}
    parts, tris = [], []
    mass = volume = 0.0
    m1, v1, m2 = np.zeros(3), np.zeros(3), np.zeros((3, 3))
    for block in re.findall(r"<external_part.*?</external_part>", clean("new_marty.scn"), re.S):
        get = lambda pattern: re.search(pattern, block).group(1)
        name, mesh, material = get(r'name="([^"]+)"'), get(r'meshes/([^"]+)"'), get(r'<material name="([^"]+)"')
        scale = float(get(r'scale="([^"]+)"'))
        rpy, xyz = re.search(r'<compound_transform rpy="([^"]+)" xyz="([^"]+)"', block).groups()
        turn = TO_ROS @ Rotation.from_euler("xyz", [float(x) for x in rpy.split()]).as_matrix()
        shift = TO_ROS @ np.array([float(x) for x in xyz.split()])
        # Measure at the part's own origin, then move it. The thruster case is not a sealed
        # shape, so measuring it after the move gives a different volume in every position.
        t = read_obj(data / "meshes" / mesh) * scale
        vol, c0, s0 = solid(t)
        t = t @ turn.T + shift
        centre = turn @ c0 + shift
        second = turn @ (s0 - vol * np.outer(c0, c0)) @ turn.T + vol * np.outer(centre, centre)
        rho = density[material]
        mass += rho * vol; volume += vol
        m1 += rho * vol * centre; v1 += vol * centre; m2 += rho * second
        tris.append(t)
        parts.append({"name": name, "mesh": mesh, "scale": scale, "mass": round(float(rho * vol), 4),
                      "volume_cm3": round(float(vol) * 1e6, 1), "low": t.min((0, 1)).round(4).tolist(), "high": t.max((0, 1)).round(4).tolist(),
                      "xyz": shift.round(6).tolist(),
                      "rpy": Rotation.from_matrix(turn).as_euler("xyz").round(6).tolist()})
    cog, cob = m1 / mass, v1 / volume
    m2 -= mass * np.outer(cog, cog)
    inertia = np.trace(m2) * np.eye(3) - m2

    thrusters = {}
    for name, block in re.findall(r'<actuator name="(\w+)-thruster"(.*?)</actuator>', clean("new_marty.scn"), re.S):
        rpy, xyz = re.search(r'<origin rpy="([^"]+)" xyz="([^"]+)"', block).groups()
        push = TO_ROS @ Rotation.from_euler("xyz", [float(x) for x in rpy.split()]).as_matrix()[:, 0]
        thrusters[name] = {"xyz": (TO_ROS @ [float(x) for x in xyz.split()]).round(6).tolist(),
                           "push": (push.round(4) + 0.0).tolist()}      # direction of a positive force

    every = np.concatenate(tris) - cog
    seen = [silhouette(every, axis) for axis in range(3)]
    half = 0.5 * WATER * DRAG_COEFF
    drag = [half * area for area, _ in seen]
    # turning about x sweeps the side (y) and top (z) silhouettes, and so on
    turn_drag = [half * (seen[1][1][2] + seen[2][1][1]), half * (seen[0][1][2] + seen[2][1][0]),
                 half * (seen[0][1][1] + seen[1][1][0])]
    displaced = WATER * volume
    added = [min(r * displaced, ADDED_LIMIT * mass) for r in ADDED_RATIO]
    r = lambda x, n=4: np.round(x, n).tolist()
    out = {"mass": round(float(mass), 4), "volume": round(float(volume), 7), "water_density": WATER,
           "cog": r(cog), "cob": r(cob), "inertia": r(np.diag(inertia)),
           "inertia_cross": r([inertia[0, 1], inertia[0, 2], inertia[1, 2]]),
           "silhouette_m2": r([a for a, _ in seen]), "drag": r(drag, 2), "turn_drag": r(turn_drag, 3),
           "added_mass": r(added, 2), "added_inertia": r(0.5 * np.diag(inertia), 3),
           "size": [r(every.min((0, 1)) + cog), r(every.max((0, 1)) + cog)], "thrusters": thrusters, "parts": parts}
    (REPO / "config").mkdir(exist_ok=True)
    with open(REPO / "config" / "marty_numbers.yaml", "w") as f:
        f.write("# Written by tools/weigh_marty.py. Axes: x forward, y left, z up. SI units.\n")
        yaml.safe_dump(out, f, sort_keys=False, default_flow_style=None, width=150)
    for k, v in out.items():
        if k not in ("parts", "thrusters"):
            print(f"{k:15s} {v}")
    print(f"floats?         weighs {mass:.3f} kg, pushes aside {displaced:.3f} kg of water, so he "
          f"{'sinks' if mass > displaced else 'floats'} with {abs(mass - displaced) * 9.81:.1f} N")


if __name__ == "__main__":
    main()
