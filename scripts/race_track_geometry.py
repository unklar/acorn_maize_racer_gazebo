"""Geometry and mesh helpers for the procedural open race-track world."""
import math
import os
import xml.etree.ElementTree as ET

import generate_maize_field as gm

MARKING_OFFSET = 0.04
ROAD_MARK_OFFSET = 0.014

FONT = {
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
    "I": ["11111", "00100", "00100", "00100", "00100", "00100", "11111"],
    "N": ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
}


MAIN_STEP = 0.2            # internal centerline sampling (m)
START_STRAIGHT = 12.0      # straight after the start line (m)
FINISH_STRAIGHT = 12.0     # straight before the finish line (m)
GATE_KEEP_OUT = 18.0       # other track parts stay this far from start/finish
MAX_ATTEMPTS = 60


class CurveSpec:
    """Curve parameters of the race track, see ``sim.yaml``.

    ``density`` is the mean number of curves per 100 m; every curve turns by
    an angle drawn from [angle_min, angle_max] (degrees) on a radius drawn
    from [radius_min, radius_max] (m), joined by straights.
    """

    def __init__(self, density=3.0, angle_min=20.0, angle_max=90.0,
                 radius_min=8.0, radius_max=30.0):
        self.density = max(0.0, float(density))
        a0, a1 = sorted((float(angle_min), float(angle_max)))
        self.angle_min = math.radians(max(1.0, min(180.0, a0)))
        self.angle_max = math.radians(max(1.0, min(180.0, a1)))
        r0, r1 = sorted((float(radius_min), float(radius_max)))
        self.radius_min = max(1.0, r0)
        self.radius_max = max(self.radius_min, r1)


class _Grid:
    """Spatial hash of sampled centerline points for overlap checks."""

    def __init__(self, cell):
        self.cell = max(1.0, cell)
        self.cells = {}

    def _key(self, x, y):
        return (int(math.floor(x / self.cell)), int(math.floor(y / self.cell)))

    def add(self, s, x, y):
        self.cells.setdefault(self._key(x, y), []).append((s, x, y))

    def conflicts(self, s, x, y, min_dist, min_ds):
        kx, ky = self._key(x, y)
        reach = int(math.ceil(min_dist / self.cell))
        d2 = min_dist * min_dist
        for ix in range(kx - reach, kx + reach + 1):
            for iy in range(ky - reach, ky + reach + 1):
                for ps, px, py in self.cells.get((ix, iy), ()):
                    if abs(s - ps) > min_ds and \
                            (px - x) ** 2 + (py - y) ** 2 < d2:
                        return True
        return False


def _piece_points(state, kind, value, radius, sign, step):
    """Sample a straight (value=length) or arc (value=angle) piece."""
    x, y, h, s = state
    pts = []
    if kind == "straight":
        n = max(1, int(math.ceil(value / step)))
        for i in range(1, n + 1):
            d = value * i / n
            pts.append((s + d, x + math.cos(h) * d, y + math.sin(h) * d, h))
    else:
        arc = radius * value
        n = max(1, int(math.ceil(arc / step)))
        cx = x - sign * math.sin(h) * radius
        cy = y + sign * math.cos(h) * radius
        for i in range(1, n + 1):
            a = value * i / n
            hh = h + sign * a
            pts.append((s + arc * i / n,
                        cx + sign * math.sin(hh) * radius,
                        cy - sign * math.cos(hh) * radius, hh))
    return pts


def _sample_curvy_track(length, spec, separation, rng):
    """Build a non-overlapping centerline from straights and circular arcs.

    The curve sequence is random; each piece is checked against everything
    placed so far so that two parts of the track (and their maize borders)
    never come closer than ``separation``.  Returns points spaced MAIN_STEP
    apart, starting at the origin heading along +x.
    """
    separation = max(2.0, separation)
    # Pairs closer than this along the track are neighbours, not overlaps.
    min_ds = max(3.0 * separation, 0.5 * math.pi * separation + separation)
    r_min = spec.radius_min
    r_max = spec.radius_max
    mean_arc = 0.5 * (r_min + r_max) * 0.5 * (spec.angle_min + spec.angle_max)
    if spec.density > 1e-6:
        mean_straight = max(1.0, 100.0 / spec.density - mean_arc)
    else:
        mean_straight = length
    # Allow the heading to wander, but not to spiral around.
    heading_limit = max(math.radians(100.0),
                        0.5 * spec.angle_max + math.radians(60.0))
    end_s = length - FINISH_STRAIGHT

    def gate_clear(ds, dist):
        # The track may not come back to the start/finish area; points that
        # simply lead away from it (dist close to ds) are fine.
        return ds < min_ds or dist >= min(GATE_KEEP_OUT, 0.8 * ds)

    def far_from_start(s, x, y):
        return gate_clear(s, math.hypot(x, y))

    for attempt in range(MAX_ATTEMPTS):
        grid = _Grid(separation)
        pts = [(0.0, 0.0, 0.0, 0.0)]
        grid.add(0.0, 0.0, 0.0)
        # Lead-in behind the start line belongs to the track as well.
        for i in range(1, 11):
            grid.add(-i, -float(i), 0.0)
        ok = True

        def try_add(piece):
            for s, x, y, _ in piece:
                if s > end_s:
                    break
                if grid.conflicts(s, x, y, separation, min_ds) or \
                        not far_from_start(s, x, y):
                    return False
            for s, x, y, h in piece:
                pts.append((s, x, y, h))
                grid.add(s, x, y)
            return True

        first = _piece_points((0.0, 0.0, 0.0, 0.0), "straight",
                              START_STRAIGHT, 0.0, 1.0, MAIN_STEP)
        try_add(first)
        while ok and pts[-1][0] < end_s:
            state = (pts[-1][1], pts[-1][2], pts[-1][3], pts[-1][0])
            heading = pts[-1][3]
            straight = mean_straight * rng.uniform(0.3, 1.7)
            if spec.density <= 1e-6:
                straight = end_s - state[3] + 1.0
            if not try_add(_piece_points(state, "straight", straight,
                                         0.0, 1.0, MAIN_STEP)):
                if spec.density <= 1e-6:
                    ok = False
                    continue
                # No room straight ahead: curve away right here.
            if pts[-1][0] >= end_s or spec.density <= 1e-6:
                continue
            state = (pts[-1][1], pts[-1][2], pts[-1][3], pts[-1][0])
            heading = pts[-1][3]
            placed = False
            for _ in range(16):
                angle = rng.uniform(spec.angle_min, spec.angle_max)
                radius = rng.uniform(r_min, r_max)
                toward = -1.0 if heading > 0.0 else 1.0
                bias = 0.5 + 0.45 * min(1.0, abs(heading) / heading_limit)
                sign = toward if rng.random() < bias else -toward
                for candidate in (sign, -sign):
                    if abs(heading + candidate * angle) > heading_limit:
                        continue
                    piece = _piece_points(state, "arc", angle, radius,
                                          candidate, MAIN_STEP)
                    if try_add(piece):
                        placed = True
                        break
                if placed:
                    break
            if not placed:
                ok = False
        if not ok:
            continue
        # Cut at the end of the curvy part and add the finish straight.
        while len(pts) > 1 and pts[-1][0] > end_s:
            pts.pop()
        state = (pts[-1][1], pts[-1][2], pts[-1][3], pts[-1][0])
        tail = _piece_points(state, "straight", length - state[3],
                             0.0, 1.0, MAIN_STEP)
        run_off = _piece_points((tail[-1][1], tail[-1][2], tail[-1][3],
                                 tail[-1][0]), "straight", 12.0,
                                0.0, 1.0, MAIN_STEP)
        if not all(not grid.conflicts(s, x, y, separation, min_ds)
                   and far_from_start(s, x, y) for s, x, y, _ in tail + run_off):
            continue
        pts.extend(tail)
        fx, fy = pts[-1][1], pts[-1][2]
        if not all(gate_clear(length - s, math.hypot(x - fx, y - fy))
                   for s, x, y, _ in pts):
            continue
        return _resample(pts, length), attempt
    raise RuntimeError(
        "could not generate a non-overlapping race track with these curve "
        "settings; lower track_curve_density/track_curve_angle_max or "
        "track_curve_radius_max")


def _resample(pts, length):
    count = max(24, int(round(length / MAIN_STEP)) + 1)
    out = []
    j = 0
    for i in range(count):
        target = length * i / (count - 1)
        while j + 1 < len(pts) and pts[j + 1][0] < target:
            j += 1
        if j + 1 >= len(pts):
            out.append((pts[-1][1], pts[-1][2]))
            continue
        a, b = pts[j], pts[j + 1]
        seg = b[0] - a[0]
        u = (target - a[0]) / seg if seg > 1e-12 else 0.0
        out.append((a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u))
    return out


class RaceTrack:
    def __init__(self, main, length, lead_in, run_off, step):
        self.main = main
        self.length = length
        self.lead_in = lead_in
        self.run_off = run_off
        self.step = max(0.2, step)
        self.main_step = length / max(1, len(main) - 1)
        t0 = (main[1][0] - main[0][0], main[1][1] - main[0][1])
        l0 = math.hypot(*t0) or 1.0
        self.t0 = (t0[0] / l0, t0[1] / l0)
        te = (main[-1][0] - main[-2][0], main[-1][1] - main[-2][1])
        le = math.hypot(*te) or 1.0
        self.te = (te[0] / le, te[1] / le)
        total = length + lead_in + run_off
        n = max(2, int(round(total / self.step)) + 1)
        values = {round(-lead_in + total * i / (n - 1), 6) for i in range(n)}
        values.add(0.0)
        values.add(round(length, 6))
        self.s_values = sorted(values)
        self.attempts = 0

    @classmethod
    def generate(cls, length, spec, separation, step, lead_in, run_off, rng):
        main, attempts = _sample_curvy_track(length, spec, separation, rng)
        track = cls(main, length, lead_in, run_off, step)
        track.attempts = attempts
        return track

    def curvature(self, s):
        """Signed curvature (1/m, positive = left turn) at arc length s."""
        if s <= 0.0 or s >= self.length:
            return 0.0
        eps = 0.6
        h0 = self.pose(max(0.0, s - eps))["heading"]
        h1 = self.pose(min(self.length, s + eps))["heading"]
        dh = math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))
        return dh / (min(self.length, s + eps) - max(0.0, s - eps))

    def turn_stats(self, threshold=0.01):
        """Return (curve count, max turn angle deg, min radius m)."""
        curves, current, max_turn, min_radius = 0, 0.0, 0.0, float("inf")
        s = 0.0
        while s <= self.length:
            k = self.curvature(s)
            if abs(k) > threshold:
                if current * k < 0.0:
                    # S-bend: a new curve starts without a straight between.
                    max_turn = max(max_turn, abs(math.degrees(current)))
                    current = 0.0
                if current == 0.0:
                    curves += 1
                current += k * 0.5
                min_radius = min(min_radius, 1.0 / abs(k))
            elif current != 0.0:
                max_turn = max(max_turn, abs(math.degrees(current)))
                current = 0.0
            s += 0.5
        max_turn = max(max_turn, abs(math.degrees(current)))
        return curves, max_turn, min_radius

    def xy(self, s):
        if s < 0.0:
            return (self.main[0][0] + self.t0[0] * s,
                    self.main[0][1] + self.t0[1] * s)
        if s > self.length:
            d = s - self.length
            return (self.main[-1][0] + self.te[0] * d,
                    self.main[-1][1] + self.te[1] * d)
        pos = s / self.main_step
        idx = max(0, min(len(self.main) - 2, int(math.floor(pos))))
        u = max(0.0, min(1.0, pos - idx))
        a, b = self.main[idx], self.main[idx + 1]
        return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)

    def pose(self, s):
        eps = min(0.35, max(0.05, self.step * 0.25))
        if s < 0.0:
            heading = math.atan2(self.t0[1], self.t0[0])
        elif s > self.length:
            heading = math.atan2(self.te[1], self.te[0])
        else:
            s0, s1 = max(0.0, s - eps), min(self.length, s + eps)
            x0, y0 = self.xy(s0)
            x1, y1 = self.xy(s1)
            heading = math.atan2(y1 - y0, x1 - x0)
        x, y = self.xy(s)
        return {"x": x, "y": y, "heading": heading,
                "nx": -math.sin(heading), "ny": math.cos(heading), "s": s}

    def scenery_points(self):
        return [self.xy(s) for s in self.s_values]


class Mesh:
    def __init__(self):
        self.v, self.vt, self.vn, self.faces = [], [], [], []

    def add_quad(self, points, uvs=None, normals=None, material=None):
        if uvs is None:
            uvs = [(0.0, 0.0)] * 4
        if normals is None:
            p0, p1, p2 = points[0], points[1], points[2]
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            length = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            normals = [(nx / length, ny / length, nz / length)] * 4
        base = len(self.v)
        for point, uv, normal in zip(points, uvs, normals):
            self.v.append(point)
            self.vt.append(uv)
            self.vn.append(normal)
        for tri in ((0, 1, 2), (0, 2, 3)):
            self.faces.append((tuple(base + k for k in tri), material))

    def write(self, path, mtllib=None):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write("# generated race track mesh\n")
            if mtllib:
                f.write(f"mtllib {mtllib}\n")
            for x, y, z in self.v:
                f.write(f"v {x:.5f} {y:.5f} {z:.6f}\n")
            for u, v in self.vt:
                f.write(f"vt {u:.5f} {v:.5f}\n")
            for x, y, z in self.vn:
                f.write(f"vn {x:.5f} {y:.5f} {z:.5f}\n")
            current = object()
            for indices, material in self.faces:
                if material != current:
                    current = material
                    if material:
                        f.write(f"usemtl {material}\n")
                a, b, c = indices
                f.write(f"f {a+1}/{a+1}/{a+1} {b+1}/{b+1}/{b+1} "
                        f"{c+1}/{c+1}/{c+1}\n")


def surface_normal(height, x, y, eps=0.25):
    dx = (height(x + eps, y) - height(x - eps, y)) / (2.0 * eps)
    dy = (height(x, y + eps) - height(x, y - eps)) / (2.0 * eps)
    length = math.sqrt(dx * dx + dy * dy + 1.0)
    return (-dx / length, -dy / length, 1.0 / length)


def lateral_point(state, offset, height, z_offset):
    x = state["x"] + state["nx"] * offset
    y = state["y"] + state["ny"] * offset
    return (x, y, height(x, y) + z_offset)


def _text_mesh(path, text, beam_z, pixel=0.07, x=-0.245):
    mesh = Mesh()
    total_w = (len(text) * 6 - 1) * pixel
    bottom = beam_z - 3.5 * pixel
    for ci, char in enumerate(text):
        rows = FONT.get(char, FONT["H"])
        for row, line in enumerate(rows):
            for col, bit in enumerate(line):
                if bit != "1":
                    continue
                y1 = total_w * 0.5 - (ci * 6 + col) * pixel
                y0 = y1 - pixel
                z0 = bottom + (6 - row) * pixel
                z1 = z0 + pixel
                mesh.add_quad([(x, y0, z0), (x, y0, z1),
                               (x, y1, z1), (x, y1, z0)],
                              normals=[(-1.0, 0.0, 0.0)] * 4)
    mesh.write(path)


def add_markings(world, field_dir, track, args, height):
    """Add only the checkered start/finish lines on the grass."""
    mesh_dir = os.path.join(field_dir, "track_markings", "meshes")
    black, checker_white = Mesh(), Mesh()
    mark_z = MARKING_OFFSET + ROAD_MARK_OFFSET

    def add_checker(s_center, length_along=1.2, n_cols=12, n_rows=2):
        for r in range(n_rows):
            sa = s_center - length_along * 0.5 + length_along * r / n_rows
            sb = s_center - length_along * 0.5 + length_along * (r + 1) / n_rows
            pa, pb = track.pose(sa), track.pose(sb)
            for col in range(n_cols):
                lat0 = -args.track_width * 0.5 + 0.18 + \
                    (args.track_width - 0.36) * col / n_cols
                lat1 = -args.track_width * 0.5 + 0.18 + \
                    (args.track_width - 0.36) * (col + 1) / n_cols
                pts = [
                    lateral_point(pa, lat0, height, mark_z + 0.002),
                    lateral_point(pa, lat1, height, mark_z + 0.002),
                    lateral_point(pb, lat1, height, mark_z + 0.002),
                    lateral_point(pb, lat0, height, mark_z + 0.002)]
                target = black if (r + col) % 2 == 0 else checker_white
                target.add_quad(pts, normals=[(0, 0, 1)] * 4)

    add_checker(0.0)
    add_checker(track.length)
    black.write(os.path.join(mesh_dir, "checker_black.obj"))
    checker_white.write(os.path.join(mesh_dir, "checker_white.obj"))

    model = ET.SubElement(world, "model", {"name": "track_markings"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    specs = [
        ("checker_black", "checker_black.obj", (0.025, 0.025, 0.03)),
        ("checker_white", "checker_white.obj", (0.92, 0.91, 0.88)),
    ]
    for name, filename, color in specs:
        vis = ET.SubElement(link, "visual", {"name": name})
        ET.SubElement(vis, "cast_shadows").text = "false"
        geo = ET.SubElement(vis, "geometry")
        ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
            f"model://track_markings/meshes/{filename}")
        gm._sdf_material(vis, color, roughness=0.78)


def add_gantry(world, field_dir, name, label, track, s, args, height,
               accent, beam_height=5.2):
    pose = track.pose(s)
    z = height(pose["x"], pose["y"]) + MARKING_OFFSET
    _text_mesh(os.path.join(field_dir, name, "meshes", "text.obj"), label,
               beam_height + 0.15, pixel=0.072)
    model = ET.SubElement(world, "model", {"name": name})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{pose['x']:.4f} {pose['y']:.4f} {z:.4f} 0 0 {pose['heading']:.6f}")
    link = ET.SubElement(model, "link", {"name": "link"})
    pillar_y = args.track_width * 0.5 + 0.55
    nseg = 8
    seg_h = beam_height / nseg
    white, dark = (0.90, 0.90, 0.87), (0.10, 0.11, 0.13)
    for side in (-1.0, 1.0):
        for k in range(nseg):
            color = accent if k % 2 == 0 else white
            gm._box_visual(link, f"pillar_{side}_{k}",
                           f"0 {side * pillar_y:.3f} {(k + 0.5) * seg_h:.3f} 0 0 0",
                           (0.28, 0.28, seg_h * 0.98), color)
        gm._box_visual(link, f"foot_{side}",
                       f"0 {side * pillar_y:.3f} 0.12 0 0 0",
                       (0.72, 0.72, 0.24), dark)
        gm._cylinder_visual(link, f"pole_{side}",
                            f"0 {side * pillar_y:.3f} {beam_height + 0.75:.3f} 0 0 0",
                            0.035, 1.3, (0.68, 0.70, 0.72))
        gm._box_visual(link, f"flag_{side}",
                       f"0 {side * (pillar_y + 0.28):.3f} {beam_height + 1.15:.3f} 0 0 0",
                       (0.04, 0.52, 0.32), accent)
    beam_z, beam_w = beam_height + 0.15, args.track_width + 1.35
    gm._box_visual(link, "beam", f"0 0 {beam_z:.3f} 0 0 0",
                   (0.42, beam_w, 0.64), dark)
    ncols = 16
    cell_w = (beam_w - 0.12) / ncols
    for trim_z in (beam_z - 0.27, beam_z + 0.27):
        for c in range(ncols):
            y = -beam_w * 0.5 + 0.06 + (c + 0.5) * cell_w
            color = white if c % 2 == 0 else (0.03, 0.03, 0.04)
            gm._box_visual(link, f"trim_{trim_z:.2f}_{c}",
                           f"-0.22 {y:.3f} {trim_z:.3f} 0 0 0",
                           (0.035, cell_w * 0.96, 0.16), color)
    vis = ET.SubElement(link, "visual", {"name": "text"})
    ET.SubElement(vis, "cast_shadows").text = "false"
    geo = ET.SubElement(vis, "geometry")
    ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = (
        f"model://{name}/meshes/text.obj")
    gm._sdf_material(vis, (0.96, 0.96, 0.92), roughness=0.55, double_sided=True)
    return model
