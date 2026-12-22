"""Builds the AdvantageScope files for the virtual robot into virtual-robot/assets.

    python -m pip install numpy pillow
    python make_assets.py

Needs mill_field.json (the mill's measurements) and cad/dutchman_cad.bin.gz (Dutchman's part shapes,
read from the Onshape "Robot" assembly on 2026-12-21). Run it again after changing mill_field.json.

AdvantageScope throws away textures, so everything here is plain coloured shapes.
"""
import base64
import gzip
import json
import math
import struct
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
OUT = HERE / "assets"
FT = 0.3048
IN = 0.0254

# Team 11's colours: gold and black (frc-colors.com). The greys are there so a black robot still shows up.
GOLD, BLACK = "ffc100", "0b0b0c"
CARPET, GRID, GRID_5FT = "3a3b3f", "54565b", "a88a2a"
FLOOR_WORDS, FLOOR_COLOR = "MORT 11", "5c4f22"


# ---------------------------------------------------------------- mesh helpers
class Model:
    """Coloured triangles, saved as a .glb file."""

    def __init__(self):
        self.tris = {}  # (r, g, b, a) -> list of (n, 3, 3) arrays, metres

    def add(self, color, tris):
        if len(tris):
            self.tris.setdefault(tuple(color), []).append(np.asarray(tris, float))

    def box(self, color, x0, y0, z0, x1, y1, z1):
        c = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        self.add(color, [c[[a, b, d]] for a, b, _, d in quads] + [c[[b, e, d]] for _, b, e, d in quads])

    def count(self):
        return sum(len(t) for parts in self.tris.values() for t in parts)

    def save(self, path, name):
        blob = bytearray()
        views, accessors, materials, primitives = [], [], [], []

        def accessor(data, kind, target, ctype):
            while len(blob) % 4:
                blob.append(0)
            raw = data.tobytes()
            views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(raw), "target": target})
            blob.extend(raw)
            a = {"bufferView": len(views) - 1, "componentType": ctype, "type": kind,
                 "count": len(data)}
            if kind == "VEC3":
                a["min"], a["max"] = data.min(0).tolist(), data.max(0).tolist()
            accessors.append(a)
            return len(accessors) - 1

        for color, parts in self.tris.items():
            t = np.concatenate(parts)
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            size = np.linalg.norm(n, axis=1)
            t, n = t[size > 1e-12], n[size > 1e-12] / size[size > 1e-12][:, None]
            if not len(t):
                continue
            # Share a corner only between triangles facing the same way, so edges stay crisp.
            v = np.concatenate([t.reshape(-1, 3).round(5), np.repeat(n, 3, 0).round(2)], 1)
            v, index = np.unique(v, axis=0, return_inverse=True)
            normal = v[:, 3:] / np.linalg.norm(v[:, 3:], axis=1)[:, None]
            material = {"pbrMetallicRoughness": {"baseColorFactor": list(color), "metallicFactor": 0,
                                                 "roughnessFactor": 0.8}, "doubleSided": True}
            if color[3] < 1:
                material["alphaMode"] = "BLEND"
            materials.append(material)
            primitives.append({
                "attributes": {
                    "POSITION": accessor(v[:, :3].astype("<f4"), "VEC3", 34962, 5126),
                    "NORMAL": accessor(normal.astype("<f4"), "VEC3", 34962, 5126)},
                "indices": accessor(index.reshape(-1).astype("<u4"), "SCALAR", 34963, 5125),
                "material": len(materials) - 1})
        while len(blob) % 4:
            blob.append(0)
        doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
               "nodes": [{"mesh": 0, "name": name}], "meshes": [{"name": name, "primitives": primitives}],
               "materials": materials, "accessors": accessors, "bufferViews": views,
               "buffers": [{"byteLength": len(blob)}]}
        text = json.dumps(doc, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(
            struct.pack("<III", 0x46546C67, 2, 28 + len(text) + len(blob))
            + struct.pack("<II", len(text), 0x4E4F534A) + text
            + struct.pack("<II", len(blob), 0x004E4942) + bytes(blob))
        print(f"  {path.relative_to(OUT)}: {self.count()} triangles, {path.stat().st_size / 1e6:.1f} MB")


def rgb(hex_color, alpha=1.0):
    """glTF wants linear colour, not the sRGB numbers in a colour picker."""
    c = [int(hex_color[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return tuple(round(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4, 4) for v in c) + (alpha,)


def write_config(folder, config):
    (OUT / folder).mkdir(parents=True, exist_ok=True)
    (OUT / folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")


# ---------------------------------------------------------------- the mill
SEGMENTS = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd",
            "6": "afgedc", "7": "abc", "8": "abcdefg", "9": "abcdfg"}


def digits(model, color, text, x, y, z, h):
    """Flat calculator-style numbers centred on (x, y), read from the bottom_long side."""
    w, t = h * 0.5, h * 0.12
    x -= (len(text) * (w + 2 * t) - 2 * t) / 2
    y -= h / 2
    for ch in text:
        for s in SEGMENTS[ch]:
            x0, y0, x1, y1 = {"a": (0, h - t, w, h), "g": (0, (h - t) / 2, w, (h + t) / 2), "d": (0, 0, w, t),
                              "f": (0, h / 2, t, h), "b": (w - t, h / 2, w, h),
                              "e": (0, 0, t, h / 2), "c": (w - t, 0, w, h / 2)}[s]
            model.box(color, x + x0, y + y0, z, x + x1, y + y1, z + 0.002)
        x += w + 2 * t


LETTERS = {"M": "10001 11011 10101 10101 10001 10001 10001", "O": "01110 10001 10001 10001 10001 10001 01110",
           "R": "11110 10001 10001 11110 10100 10010 10001", "T": "11111 00100 00100 00100 00100 00100 00100",
           "1": "00100 01100 00100 00100 00100 00100 01110", " ": "0 0 0 0 0 0 0"}


def words(model, color, text, x, y, z, cell):
    """Block letters centred on (x, y), read from the bottom_long side."""
    rows = [LETTERS[ch].split() for ch in text]
    x -= cell * (sum(len(r[0]) + 1 for r in rows) - 1) / 2
    y += cell * 3.5
    for letter in rows:
        for j, row in enumerate(letter):
            for i, on in enumerate(row):
                if on == "1":
                    model.box(color, x + i * cell, y - (j + 1) * cell, 0, x + (i + 1) * cell, y - j * cell, z)
        x += cell * (len(letter[0]) + 1)


def make_field(mill):
    length, width = mill["carpet_length_ft"] * FT, mill["carpet_width_ft"] * FT
    # Built in mill coordinates (0, 0 at the taped corner), then turned to AdvantageScope's:
    # centre of the field, +X toward the blue wall. The taped corner is the blue corner.
    m = Model()
    m.box(rgb(CARPET), 0, 0, -0.02, length, width, 0)
    words(m, rgb(FLOOR_COLOR), FLOOR_WORDS, length / 2, width / 2, 0.003, 0.14)
    for i in range(int(mill["carpet_length_ft"]) + 1):
        big = i % 5 == 0
        w = 0.010 if big else 0.004
        m.box(rgb(GRID_5FT if big else GRID), i * FT - w, 0, 0, i * FT + w, width, 0.005 if big else 0.0015)
    for i in range(int(mill["carpet_width_ft"]) + 1):
        big = i % 5 == 0
        w = 0.010 if big else 0.004
        m.box(rgb(GRID_5FT if big else GRID), 0, i * FT - w, 0, length, i * FT + w, 0.005 if big else 0.0015)
    for i in range(5, int(mill["carpet_length_ft"]) + 1, 5):
        digits(m, rgb(GOLD), str(i), i * FT, 1.0 * FT, 0.006, 0.28)
    for i in range(5, int(mill["carpet_width_ft"]), 5):
        digits(m, rgb(GOLD), str(i), 1.0 * FT, i * FT, 0.006, 0.28)
    # Tape at (0, 0): a red leg along +X and a green one along +Y, like AdvantageScope's axes.
    m.box(rgb("e5484d"), 0, 0, 0, 2 * FT, 0.05, 0.006)
    m.box(rgb("30a46c"), 0, 0, 0, 0.05, 2 * FT, 0.006)
    start = mill["start"]
    sx, sy = start["x_ft"] * FT, start["y_ft"] * FT
    m.box(rgb(GOLD), sx - 0.20, sy - 0.02, 0, sx + 0.20, sy + 0.02, 0.008)
    m.box(rgb(GOLD), sx - 0.02, sy - 0.20, 0, sx + 0.02, sy + 0.20, 0.008)

    # Walls are drawn low so they don't block the view, lowest on the side the camera looks over.
    # The robot still can't cross them. Black with a gold top.
    gap = {k: (None if v is None else v * FT) for k, v in mill["wall_gap_ft"].items()}
    x0, x1 = -(gap["near_short"] or 0), length + (gap["far_short"] or 0)
    y0, y1 = -(gap["bottom_long"] or 0), width + (gap["top_long"] or 0)
    t = 0.05

    def wall(xa, ya, xb, yb, h=0.25):
        m.box(rgb("1a1a1c"), xa, ya, 0, xb, yb, h - 0.03)
        m.box(rgb(GOLD), xa, ya, h - 0.03, xb, yb, h)

    if gap["near_short"] is not None:
        wall(x0 - t, y0, x0, y1)
    if gap["far_short"] is not None:
        wall(x1, y0, x1 + t, y1)
    if gap["bottom_long"] is not None:
        wall(x0 - t, y0 - t, x1 + t, y0, 0.10)
    if gap["top_long"] is not None:
        wall(x0 - t, y1, x1 + t, y1 + t)
    for o in mill["obstacles"]:
        ox, oy = o["x_ft"] * FT, o["y_ft"] * FT
        m.box(rgb("a5784f"), ox, oy, 0, ox + o["length_ft"] * FT, oy + o["width_ft"] * FT,
              o.get("height_ft", 3) * FT)
    tags = []
    for tag in mill["tags"]:
        px, py, pz = tag["x_ft"] * FT, tag["y_ft"] * FT, tag["height_in"] * IN
        a = math.radians(tag["facing_deg"])
        ux, uy = round(math.cos(a)), round(math.sin(a))
        # A board behind the tag, from the floor up.
        half, back = 0.13, 0.02
        xs = sorted((px - ux * back - abs(uy) * half, px - ux * 0.004 + abs(uy) * half))
        ys = sorted((py - uy * back - abs(ux) * half, py - uy * 0.004 + abs(ux) * half))
        m.box(rgb(BLACK), xs[0], ys[0], 0, xs[1], ys[1], pz + half)
        tags.append({"variant": "36h11-6.5in", "id": tag["id"],
                     "rotations": [{"axis": "z", "degrees": (tag["facing_deg"] + 180) % 360}],
                     "position": [length / 2 - px, width / 2 - py, pz]})
    flip = np.array([-1.0, -1.0, 1.0])
    centre = np.array([length / 2, width / 2, 0])
    for parts in m.tris.values():
        for t_ in parts:
            t_[:] = (t_ - centre) * flip

    m.save(OUT / "Field3d_Mill" / "model.glb", "mill")
    coral, algae = Model(), Model()
    coral.add(rgb("f4f4f2"), tube(4.5 / 2 * IN, 4.0 / 2 * IN, 11.875 * IN))
    algae.add(rgb("3fbf9b"), ball(16.25 / 2 * IN))
    coral.save(OUT / "Field3d_Mill" / "model_0.glb", "coral")
    algae.save(OUT / "Field3d_Mill" / "model_1.glb", "algae")
    piece = {"rotations": [], "position": [0, 0, 0], "stagedObjects": []}
    write_config("Field3d_Mill", {
        "name": "Mill", "isFTC": False, "coordinateSystem": "wall-blue", "rotations": [],
        "position": [0, 0, 0], "widthInches": length / IN, "heightInches": width / IN,
        "driverStations": [],
        "gamePieces": [{"name": "Coral", **piece}, {"name": "Algae", **piece}], "aprilTags": tags})


def tube(outer, inner, length, n=32):
    """Along X, centred."""
    a = np.linspace(0, 2 * math.pi, n + 1)
    tris = []

    def quad(p, q, r, s):
        tris.extend([[p, q, r], [p, r, s]])

    h = length / 2
    for i in range(n):
        o0, o1 = [np.array([0, outer * math.cos(v), outer * math.sin(v)]) for v in a[i:i + 2]]
        i0, i1 = [np.array([0, inner * math.cos(v), inner * math.sin(v)]) for v in a[i:i + 2]]
        e = np.array([h, 0, 0])
        quad(o0 - e, o0 + e, o1 + e, o1 - e)
        quad(i1 - e, i1 + e, i0 + e, i0 - e)
        quad(o0 + e, i0 + e, i1 + e, o1 + e)
        quad(o1 - e, i1 - e, i0 - e, o0 - e)
    return tris


def ball(r, n=24):
    def p(i, j):
        lat, lon = math.pi * (i / (n // 2) - 0.5), 2 * math.pi * j / n
        return np.array([math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)]) * r
    tris = []
    for i in range(n // 2):
        for j in range(n):
            a, b, c, d = p(i, j), p(i, j + 1), p(i + 1, j + 1), p(i + 1, j)
            tris.extend([[a, b, c], [a, c, d]])
    return tris


def make_field_2d(mill):
    from PIL import Image, ImageDraw, ImageFont
    px, pad = 30, 45  # pixels per foot, border
    length, width = mill["carpet_length_ft"], mill["carpet_width_ft"]
    w, h = round(length * px), round(width * px)
    im = Image.new("RGB", (w + 2 * pad, h + 2 * pad), "#" + BLACK)
    d = ImageDraw.Draw(im)

    def at(x, y):
        return pad + x * px, pad + h - y * px

    try:
        font = ImageFont.truetype("arialbd.ttf", 20)
    except OSError:
        font = ImageFont.load_default()
    d.rectangle([at(0, width), at(length, 0)], fill="#" + CARPET)
    try:
        big_font = ImageFont.truetype("arialbd.ttf", 130)
        d.text(at(length / 2, width / 2), FLOOR_WORDS, font=big_font, fill="#" + FLOOR_COLOR, anchor="mm")
    except OSError:
        pass  # no Arial on this computer: leave the words off
    for i in range(int(length) + 1):
        d.line([at(i, 0), at(i, width)], fill="#" + (GRID_5FT if i % 5 == 0 else GRID), width=2 if i % 5 == 0 else 1)
        if i % 5 == 0:
            d.text((at(i, 0)[0], pad + h + pad / 2), f"{i} ft", font=font, fill="#" + GOLD, anchor="mm")
    for i in range(int(width) + 1):
        d.line([at(0, i), at(length, i)], fill="#" + (GRID_5FT if i % 5 == 0 else GRID), width=2 if i % 5 == 0 else 1)
        if i % 5 == 0 and i:
            d.text((pad / 2, at(0, i)[1]), str(i), font=font, fill="#" + GOLD, anchor="mm")
    d.rectangle([at(0, width), at(length, 0)], outline="#" + GOLD, width=3)
    d.line([at(0, 0), at(2, 0)], fill="#e5484d", width=5)
    d.line([at(0, 0), at(0, 2)], fill="#30a46c", width=5)
    for tag in mill["tags"]:
        cx, cy = at(tag["x_ft"], tag["y_ft"])
        a = math.radians(tag["facing_deg"])
        cx, cy = cx - math.cos(a) * 14, cy + math.sin(a) * 14
        d.rectangle([cx - 13, cy - 13, cx + 13, cy + 13], fill="#" + GOLD)
        d.text((cx, cy), str(tag["id"]), font=font, fill="#" + BLACK, anchor="mm")
    # AdvantageScope puts the blue corner, our (0, 0), at the top right. Its orientation button
    # turns the view back so the writing is the right way up.
    im = im.rotate(180)
    (OUT / "Field2d_Mill").mkdir(parents=True, exist_ok=True)
    im.save(OUT / "Field2d_Mill" / "image.png", optimize=True)
    write_config("Field2d_Mill", {
        "name": "Mill", "isFTC": False, "coordinateSystem": "wall-blue",
        "topLeft": [pad, pad], "bottomRight": [pad + w, pad + h],
        "widthInches": length * 12, "heightInches": width * 12})
    print("  Field2d_Mill/image.png")


# ---------------------------------------------------------------- Dutchman
PIECES = ["body", "stage 1", "stage 2", "carriage", "algae arm", "coral arm"]
# How far up the CAD's elevator is drawn, mm. Stowed, each stage sits on the crossbar below it.
STOW = {"stage 1": 407, "stage 2": 815, "carriage": 1222, "algae arm": 1222, "coral arm": 1222}
# Arm pivots in the CAD, mm: (forward, up).
PIVOT = {"algae arm": (335, 1787), "coral arm": (341, 1708)}


def piece_of(path, lo, hi):
    """Which moving piece a CAD part belongs to. lo/hi are its corners in mm."""
    if path[0].startswith("Straight Algae Mech"):
        return "algae arm"
    if path[0].startswith("Coral Mechanism"):
        return "coral arm"
    if not path[0].startswith("Elevator Assembly"):
        return "body"
    name, z = path[1], lo[2]
    reach = max(abs(lo[0]), abs(hi[0]))
    if name.startswith("Small Hard Stop"):
        return "stage 1" if reach > 200 else "stage 2"
    if z > 1280:
        top = name.startswith(("Top Plate", "U bracket", "Cascade Pulley")) or (z > 1640 and reach < 10)
        return "stage 2" if top else "carriage"
    if z > 1130:
        return "stage 1"
    if z > 850:
        return "stage 2"
    if z > 700 or z < 430:
        return "body"
    return "stage 1"


def simplify(t, grid):
    """Snaps corners (mm) to a grid and drops what collapses. Shrinks the file about fourfold."""
    q = np.round(t / grid).astype(np.int32)
    keep = ((q[:, 0] != q[:, 1]).any(1) & (q[:, 1] != q[:, 2]).any(1) & (q[:, 0] != q[:, 2]).any(1))
    return q[keep] * grid


def paint_bumper(model, lo, hi):
    """A gold 11 and a gold stripe on all four sides of the bumper. lo/hi are its corners in metres."""
    gold, out, tall = rgb(GOLD), 0.004, hi[2] - lo[2]
    z0, z1 = lo[2] + 0.30 * tall, lo[2] + 0.88 * tall
    s0, s1 = lo[2] + 0.10 * tall, lo[2] + 0.18 * tall
    for axis in (0, 1):
        along, middle = 1 - axis, (lo[1 - axis] + hi[1 - axis]) / 2
        reach = (hi[along] - lo[along]) / 2 - 0.10  # stops short of the rounded corners
        for face in (lo[axis] - out, hi[axis]):
            for a, b, za, zb in ((-0.050, -0.018, z0, z1), (0.018, 0.050, z0, z1), (-reach, reach, s0, s1)):
                c0, c1 = [0, 0, za], [0, 0, zb]
                c0[axis], c1[axis], c0[along], c1[along] = face, face + out, middle + a, middle + b
                model.box(gold, *c0, *c1)


def make_robot():
    raw = gzip.decompress((HERE / "cad" / "dutchman_cad.bin.gz").read_bytes())
    n = struct.unpack("<I", raw[:4])[0]
    doc = json.loads(raw[4:4 + n])
    start = 4 + n + (n % 2)
    data = np.frombuffer(raw, "<u2", offset=start)
    models = {p: Model() for p in PIECES}
    parts = []
    for o in doc["occ"]:
        mesh = doc["meshes"][o["m"]]
        t = np.array(o["t"]).reshape(3, 4)
        for g in mesh["g"]:
            local = data[g["o"]:g["o"] + g["n"]].reshape(-1, 3, 3) * 0.1 + np.array(mesh["lo"]) * 1000
            size = (local.reshape(-1, 3).max(0) - local.reshape(-1, 3).min(0)).max()
            if size < 12:
                continue
            local = simplify(local, 2.0 if size < 60 else 3.0 if size < 200 else 4.0)
            world = local @ t[:, :3].T + t[:, 3] * 1000
            c = base64.b64decode(g["c"])
            parts.append((o["p"], mesh["name"], world, "%02x%02x%02x" % tuple(c[:3]), c[3] / 255))
    bounds = {}
    # A robot part can be drawn off in space where a CAD constraint broke; leave those out.
    wheels = [w.reshape(-1, 3) for p, name, w, _, _ in parts if name.startswith("Colson")]
    floor = min(w[:, 2].min() for w in wheels)
    print(f"  floor is {-floor:.0f} mm below the belly pan")
    skipped = set()
    for path, name, world, color, alpha in parts:
        if not len(world):
            continue
        flat = world.reshape(-1, 3)
        lo, hi = flat.min(0), flat.max(0)
        stray = path[0].startswith("SDS") and np.abs(lo[:2]).max() < 110 and np.abs(hi[:2]).max() < 110
        if stray or max(abs(lo[0]), abs(hi[0])) > 520 or max(abs(lo[1]), abs(hi[1])) > 760:
            skipped.add(f"{name} x{lo[0]:.0f}:{hi[0]:.0f} y{lo[1]:.0f}:{hi[1]:.0f}")
            continue
        piece = piece_of(path, lo, hi)
        w = world.copy()
        w[..., 2] -= STOW.get(piece, 0) + floor
        # CAD: +Y is the front, +X the right side. Robot: +X front, +Y left.
        w = np.stack([w[..., 1], -w[..., 0], w[..., 2]], -1) / 1000
        if name == "Bumper":
            color = BLACK
            paint_bumper(models[piece], w.reshape(-1, 3).min(0), w.reshape(-1, 3).max(0))
        models[piece].add(rgb(color, 1.0 if alpha > 0.9 else max(alpha, 0.3)), w)
        b = bounds.setdefault(piece, [np.full(3, 1e9), np.full(3, -1e9)])
        b[0] = np.minimum(b[0], w.reshape(-1, 3).min(0))
        b[1] = np.maximum(b[1], w.reshape(-1, 3).max(0))
    for s in sorted(skipped):
        print("  left out (drawn away from the robot):", s)
    for p, (lo, hi) in bounds.items():
        print(f"  {p}: x {lo[0]:.2f}..{hi[0]:.2f}  y {lo[1]:.2f}..{hi[1]:.2f}  z {lo[2]:.2f}..{hi[2]:.2f} m")

    components = []
    for i, p in enumerate(PIECES):
        name = "model.glb" if i == 0 else f"model_{i - 1}.glb"
        if p in PIVOT:
            fwd, up = PIVOT[p]
            pivot = np.array([fwd / 1000, 0, (up - STOW[p] - floor) / 1000])
            angle = ARM_ANGLE_IN_CAD[p]
            print(f"  {p} pivot: {pivot[0]:.3f} m forward, {pivot[2]:.3f} m up")
            # Turned so that 0 degrees is level, then moved so that the pivot is the origin.
            a = math.radians(angle)  # nose-down turn that undoes the CAD's upward angle
            turn = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
            for chunks in models[p].tris.values():
                for t in chunks:
                    t[:] = (t - pivot) @ turn.T
        if i:
            components.append({"zeroedRotations": [], "zeroedPosition": [0, 0, 0]})
        models[p].save(OUT / "Robot_Dutchman" / name, p)
    write_config("Robot_Dutchman", {
        "name": "Dutchman", "isFTC": False, "disableSimplification": False, "rotations": [],
        "position": [0, 0, 0], "cameras": [], "components": components})


# Arm angle as drawn in the CAD, degrees up from level, measured pivot to front roller.
ARM_ANGLE_IN_CAD = {"algae arm": 49.0, "coral arm": -63.0}

if __name__ == "__main__":
    mill = json.loads((HERE / "mill_field.json").read_text(encoding="utf-8"))
    print("Field:")
    make_field(mill)
    make_field_2d(mill)
    if (HERE / "cad" / "dutchman_cad.bin.gz").exists():
        print("Robot:")
        make_robot()
    else:
        print("No cad/dutchman_cad.bin.gz, so no robot model.")
