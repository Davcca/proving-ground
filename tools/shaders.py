"""Build the bundled macOS 13 Metal library or check it against the current source."""
from argparse import ArgumentParser
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "client/road.metal"


def compile_library(output):
    with TemporaryDirectory() as work:
        air = Path(work) / "road.air"
        xcode = ["/usr/bin/xcrun", "-sdk", "macosx"]
        subprocess.run(xcode + ["metal", "-std=metal3.0", "-mmacosx-version-min=13.0",
                                "-c", str(SOURCE), "-o", str(air)], check=True)
        subprocess.run(xcode + ["metallib", str(air), "-o", str(output)], check=True)


def check(resources):
    """Require one shader format. Rebuild the library from scratch when present."""
    options = [resources / name for name in ("road.metallib", "road.metal")]
    files = [p for p in options if p.is_file()]
    if len(files) != 1 or any(p.is_symlink() or (p.exists() and not p.is_file()) for p in options):
        raise ValueError("Expected one regular shader resource")
    path = files[0]
    data = path.read_bytes()
    if path.suffix == ".metal":
        if data != SOURCE.read_bytes():
            raise ValueError("Outdated shader source")
    else:
        if data[:4] != b"MTLB" or b"/Users/" in data or b"/.t3/" in data:
            raise ValueError("Unexpected Metal library or private path")
        with TemporaryDirectory() as folder:
            fresh = Path(folder) / "road.metallib"
            compile_library(fresh)
            if data != fresh.read_bytes():
                raise ValueError("Bundled shader does not match a fresh compilation")
    return path.name


if __name__ == "__main__":
    parser = ArgumentParser()
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--compile", type=Path)
    action.add_argument("--check", type=Path)
    args = parser.parse_args()
    if args.compile is not None:
        compile_library(args.compile)
    else:
        print("Verified", check(args.check))
