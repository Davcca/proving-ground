"""Prepare the unbadged candidate from the checksum-pinned CC BY vehicle.

This is the public geometry path. It reads no private override. The visibility
of the hood and trunk was recomputed on the unbadged car with tools/bake.cpp.
Keep the donor notices and adaptation credit with the generated asset.
"""
import argparse
import hashlib
from pathlib import Path
import struct
import subprocess
import tempfile

ASSETS = Path(__file__).resolve().parents[1] / "assets"
BASE = "20eed17c1edbb2f2e6fbfe711ac7ed52f9546376d2a51c329e97c47f1f8532af"
LIGHT = ASSETS / "EV01.visibility"
VISIBILITY = "5a161489be26645f88fca030ea05c764e19ff2c97eb249ae4d00d77380122e44"
# Decorative hood and boot lettering, wheel script and both scroll controls.
# The replacement markings and switchgear are built in car.cpp.
BADGES = {
    (b"shell_1281", b"Chrome", 0xf3f5ff, 357, 276),
    (b"shell_1536", b"Chrome", 0xeeeef1, 4856, 5933),
    (b"steering", b"WheelMetal", 0xcfd4d9, 345, 225)
}
LIDS = {(b"shell_1281", b"Body"), (b"shell_1536", b"Body")}


def sections(source):
    code, count = struct.unpack_from("<4sI", source)
    if code != b"PGA2" or count > 200:
        raise ValueError("Invalid vehicle mesh")
    cursor = 8
    for _ in range(count):
        name, mat, rgb, verts, faces = struct.unpack_from("<16s16sIII", source, cursor)
        key = name.rstrip(b"\0"), mat.rstrip(b"\0"), rgb, verts, faces
        end = cursor + 44 + 32 * verts + 12 * faces
        yield key, cursor, end
        cursor = end
    if cursor != len(source):
        raise ValueError("Unexpected mesh length")


def unbadged(source):
    if hashlib.sha256(source).hexdigest() != BASE:
        raise ValueError("Recheck provenance and badge sections on the updated car before packaging.")
    kept, found = [], []
    for key, start, end in sections(source):
        if key in BADGES:
            found.append(key)
        else:
            kept.append(source[start:end])
    if set(found) != BADGES or len(found) != len(BADGES):
        raise ValueError("Unexpected badges")
    return struct.pack("<4sI", b"PGA2", len(kept)) + b"".join(kept)


def samples(source):
    for key, start, _ in sections(source):
        if key[:2] in LIDS:
            # One float for ambient visibility. Preserve normals, vertices,
            # triangle order and binding to each moving closure exactly.
            for j in range(key[3]):
                offset = start + 44 + 32 * j + 24
                visibility, tag = struct.unpack_from("<ff", source, offset)
                if tag != -1 or not 0 <= visibility <= 1:
                    raise ValueError("Missing or invalid ambient visibility")
                yield offset


def lighting(source):
    return b"".join(source[i:i + 4] for i in samples(source))


def prototype(source):
    candidate = bytearray(unbadged(source))
    values = LIGHT.read_bytes()
    if hashlib.sha256(values).hexdigest() != VISIBILITY:
        raise ValueError("Invalid EV 01 lid lighting")
    if len(values) != 4 * sum(1 for _ in samples(candidate)):
        raise ValueError("Missing EV 01 samples")
    for j, i in enumerate(samples(candidate)):
        candidate[i:i + 4] = values[j * 4:j * 4 + 4]
    return bytes(candidate)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("destination", type=Path)
    parser.add_argument("--bake", type=Path, help="Recompute a visibility file with this tools/bake executable")
    args = parser.parse_args()
    output = args.destination
    master = ASSETS / "Highland.pgmesh"
    if output.resolve() in (master, LIGHT):
        raise ValueError("Use a separate destination")
    output.parent.mkdir(exist_ok=True, parents=True)
    source = master.read_bytes()
    if args.bake:
        with tempfile.TemporaryDirectory() as work:
            fresh = Path(work) / "EV01.pgmesh"
            fresh.write_bytes(unbadged(source))
            subprocess.run([args.bake.resolve(), fresh, "256"], check=True)
            data = lighting(fresh.read_bytes())
            print(hashlib.sha256(data).hexdigest())
            output.write_bytes(data)
    else:
        output.write_bytes(prototype(source))
