#!/usr/bin/env python3
"""Generate the SGS placeholder cargo truck OBJ and PNG texture.

The truck is intentionally simple: three boxes plus wheels. It is a stand-in
until real scenery-specific OBJ models are supplied. The model faces -Z
(north) and is authored in metres with its wheels at Y=0.
"""

from __future__ import annotations

import pathlib
import struct
import zlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "assets" / "vehicles"

# Texture atlas is 128 x 128. Each face samples a flat colour patch.
TEXTURE_SIZE = 128
PATCHES = {
    "body": (2, 2, 62, 62),
    "cab": (66, 2, 126, 62),
    "chassis": (2, 66, 62, 126),
    "tire": (66, 66, 94, 94),
    "glass": (98, 66, 126, 94),
    "accent": (66, 98, 126, 126),
}
COLORS = {
    "body": (216, 220, 226),
    "cab": (32, 92, 168),
    "chassis": (48, 51, 56),
    "tire": (20, 20, 22),
    "glass": (86, 154, 196),
    "accent": (198, 82, 42),
}


def make_pixels() -> list[bytearray]:
    rows = [bytearray([18, 18, 20] * TEXTURE_SIZE) for _ in range(TEXTURE_SIZE)]
    for name, (x0, y0, x1, y1) in PATCHES.items():
        r, g, b = COLORS[name]
        for y in range(y0, y1):
            for x in range(x0, x1):
                rows[y][x * 3 : x * 3 + 3] = bytes((r, g, b))

    # A subtle darker border makes the atlas easier to inspect.
    for name, (x0, y0, x1, y1) in PATCHES.items():
        r, g, b = COLORS[name]
        edge = bytes((max(0, r - 25), max(0, g - 25), max(0, b - 25)))
        for x in range(x0, x1):
            rows[y0][x * 3 : x * 3 + 3] = edge
            rows[y1 - 1][x * 3 : x * 3 + 3] = edge
        for y in range(y0, y1):
            rows[y][x0 * 3 : x0 * 3 + 3] = edge
            rows[y][(x1 - 1) * 3 : (x1 - 1) * 3 + 3] = edge
    return rows


def write_png(path: pathlib.Path, rows: list[bytearray]) -> None:
    def chunk(kind: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    raw = b"".join(b"\x00" + bytes(row) for row in rows)
    header = struct.pack(">IIBBBBB", TEXTURE_SIZE, TEXTURE_SIZE, 8, 2, 0, 0, 0)
    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )
    path.write_bytes(png)


class Mesh:
    def __init__(self) -> None:
        self.vertices: list[tuple[float, float, float, float, float, float, float, float]] = []
        self.indices: list[int] = []

    def add_box(self, x0: float, y0: float, z0: float, x1: float, y1: float, z1: float,
                face_patch: dict[str, str]) -> None:
        # Corner naming: p[xyz] where 0 is the low coordinate and 1 the high.
        p = {
            "000": (x0, y0, z0),
            "100": (x1, y0, z0),
            "110": (x1, y1, z0),
            "010": (x0, y1, z0),
            "001": (x0, y0, z1),
            "101": (x1, y0, z1),
            "111": (x1, y1, z1),
            "011": (x0, y1, z1),
        }

        faces = [
            ("-z", (0, 0, -1), ("000", "010", "110", "100")),
            ("+z", (0, 0, 1), ("001", "101", "111", "011")),
            ("-x", (-1, 0, 0), ("000", "001", "011", "010")),
            ("+x", (1, 0, 0), ("100", "110", "111", "101")),
            ("-y", (0, -1, 0), ("000", "100", "101", "001")),
            ("+y", (0, 1, 0), ("010", "011", "111", "110")),
        ]

        for key, normal, corners in faces:
            patch = face_patch.get(key, face_patch["default"])
            u0, v0, u1, v1 = PATCHES[patch]
            # Keep UVs inside the flat patch, away from the border lines.
            inset = 0.08
            uu0 = (u0 + (u1 - u0) * inset) / TEXTURE_SIZE
            uu1 = (u1 - (u1 - u0) * inset) / TEXTURE_SIZE
            vv0 = (v0 + (v1 - v0) * inset) / TEXTURE_SIZE
            vv1 = (v1 - (v1 - v0) * inset) / TEXTURE_SIZE
            uvs = ((uu0, vv0), (uu0, vv1), (uu1, vv1), (uu1, vv0))

            base = len(self.vertices)
            for (cx, cy, cz), (u, v) in zip((p[name] for name in corners), uvs):
                self.vertices.append(
                    (cx, cy, cz, normal[0], normal[1], normal[2], u, v)
                )
            self.indices.extend((base, base + 1, base + 2, base, base + 2, base + 3))

    def write(self, path: pathlib.Path) -> None:
        lines = [
            "I",
            "800",
            "OBJ",
            "",
            "TEXTURE cargo_truck.png",
            "GLOBAL_specular 0.25",
            f"POINT_COUNTS {len(self.vertices)} 0 0 {len(self.indices)}",
            "",
        ]
        for x, y, z, nx, ny, nz, u, v in self.vertices:
            lines.append(
                f"VT {x:.5f} {y:.5f} {z:.5f} {nx:.1f} {ny:.1f} {nz:.1f} {u:.6f} {v:.6f}"
            )
        lines.append("")
        for start in range(0, len(self.indices), 10):
            values = " ".join(str(index) for index in self.indices[start : start + 10])
            lines.append(f"IDX10 {values}")
        lines.append("")
        lines.append(f"TRIS 0 {len(self.indices)}")
        lines.append("")
        path.write_text("\n".join(lines), encoding="ascii")


def build_truck() -> Mesh:
    mesh = Mesh()

    # Chassis.
    mesh.add_box(-1.05, 0.35, -3.65, 1.05, 0.85, 4.20,
                 {"default": "chassis"})

    # Cargo body.
    mesh.add_box(-1.25, 0.85, -0.90, 1.25, 3.15, 4.20,
                 {"default": "body", "-z": "body", "+z": "body",
                  "-x": "body", "+x": "body", "+y": "body"})

    # Cab. The front is a flat glass patch so it reads as a windscreen from a
    # distance.
    mesh.add_box(-1.15, 0.85, -3.60, 1.15, 2.55, -0.90,
                 {"default": "cab", "-z": "glass", "+z": "cab",
                  "-x": "cab", "+x": "cab", "+y": "cab"})

    # Front bumper / grille.
    mesh.add_box(-1.20, 0.35, -4.00, 1.20, 0.80, -3.60,
                 {"default": "chassis", "-z": "chassis", "+y": "accent"})

    # Six wheels: two front, four rear.
    for x in (-1.36, 1.36):
        mesh.add_box(x - 0.18, 0.0, -2.95, x + 0.18, 0.92, -2.25,
                     {"default": "tire"})
        mesh.add_box(x - 0.18, 0.0, 2.35, x + 0.18, 0.92, 3.05,
                     {"default": "tire"})
    mesh.add_box(-1.36 - 0.18, 0.0, 3.20, -1.36 + 0.18, 0.92, 3.90,
                 {"default": "tire"})
    mesh.add_box(1.36 - 0.18, 0.0, 3.20, 1.36 + 0.18, 0.92, 3.90,
                 {"default": "tire"})

    return mesh


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    rows = make_pixels()
    write_png(OUT_DIR / "cargo_truck.png", rows)
    build_truck().write(OUT_DIR / "cargo_truck.obj")
    print(f"Wrote {OUT_DIR / 'cargo_truck.obj'}")
    print(f"Wrote {OUT_DIR / 'cargo_truck.png'}")


if __name__ == "__main__":
    main()
