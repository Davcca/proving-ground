"""Verify the exact offline candidate, with no codesigning identity required."""
import hashlib
from pathlib import Path
import plistlib
import re
import subprocess
import sys
import zipfile

from prototype import prototype
from shaders import check as verify_shader

ROOT = Path(__file__).resolve().parents[1]
APP = "Proving Ground.app"
FILES = {
    "Start here.txt", "Credits.txt", "LICENSE.txt",
    APP + "/Contents/Resources/Highland.pgmesh", APP + "/Contents/Resources/Highland.txt",
    APP + "/Contents/Resources/ProvingGround.icns", APP + "/Contents/Resources/MountainTour.pgc",
    APP + "/Contents/MacOS/Proving Ground", APP + "/Contents/Info.plist",
    APP + "/Contents/_CodeSignature/CodeResources",
}


def require(value, message):
    if not value:
        raise ValueError(message)


def verify(directory, archive):
    app = directory / APP
    binary = app / "Contents/MacOS/Proving Ground"
    contents = app / "Contents/Resources"
    require(not any(p.is_symlink() for p in directory.rglob("*")), "Unexpected symlink")
    inventory = {p.relative_to(directory).as_posix() for p in directory.rglob("*") if p.is_file()}
    shader = verify_shader(contents)
    expected = FILES | {APP + "/Contents/Resources/" + shader}
    require(expected == inventory, "Package manifest differs " + str(expected ^ inventory))
    source = (ROOT / "assets/Highland.pgmesh").read_bytes()
    require((contents / "Highland.pgmesh").read_bytes() == prototype(source), "Wrong car")
    tour = (contents / "MountainTour.pgc").read_bytes()
    require(hashlib.sha256(tour).hexdigest() == "459f9de376f43fd8ecec86e6f17b3172fee790d378b8e246df0bf19273ef6f94",
            "Wrong set of reference drives")
    for reference, destination in (
        ("assets/MountainTour.pgc", contents / "MountainTour.pgc"),
        ("assets/Highland.txt", contents / "Highland.txt"),
        ("assets/Highland.txt", directory / "Credits.txt"),
        ("assets/Start here.txt", directory / "Start here.txt"),
        ("LICENSE", directory / "LICENSE.txt"),
    ):
        require((ROOT / reference).read_bytes() == destination.read_bytes(), "Changed " + reference)
    data = binary.read_bytes()
    for excluded in (b"Steering.pgmesh", b"/Users/", b"/.t3/", b"assets/local/", b"EL3 26LR"):
        require(excluded not in data, "Private reference in executable")
    plist = plistlib.loads((app / "Contents/Info.plist").read_bytes())
    version = plist["CFBundleShortVersionString"]
    require(re.fullmatch(r"[0-9]+\.[0-9]+", version), "Missing product version")
    project = re.search(r"project\(ProvingGround VERSION (\d+\.\d+) ", (ROOT / "CMakeLists.txt").read_text())
    require(project and version == project.group(1), "Executable and project versions disagree")
    deps = subprocess.check_output(["otool", "-L", str(binary)], text=True).splitlines()[1:]
    require(deps and all(d.strip().startswith(("/System/Library/", "/usr/lib/")) for d in deps),
            "An external library would be needed")
    meta = subprocess.check_output(["vtool", "-show-build", str(binary)], text=True)
    require(re.search(r"\bminos\s+([0-9.]+)", meta).group(1) == plist["LSMinimumSystemVersion"] == "13.0",
            "Wrong minimum OS")
    require(subprocess.check_output(["lipo", "-archs", str(binary)], text=True).strip() == "arm64",
            "Expected Apple silicon")
    subprocess.run(["codesign", "--verify", "--deep", "--strict", str(app)], check=True)
    hashes = {}
    with zipfile.ZipFile(archive) as z:
        prefix = directory.name + "/"
        entries = [item.filename for item in z.infolist() if not item.is_dir()]
        require(len(entries) == len(expected) and set(entries) == {prefix + f for f in expected},
                "ZIP contents differ from the approved list")
        for item in sorted(expected):
            data = (directory / item).read_bytes()
            require(data == z.read(prefix + item), "Unpacked bytes differ for " + item)
            hashes[item] = hashlib.sha256(data).hexdigest()
    print("Proving Ground", version, "· arm64 · macOS target", plist["LSMinimumSystemVersion"])
    print("Ad hoc signature verified. The ZIP and extracted files match.")
    print("Verified", shader)
    print("Source mesh verified, no private mesh or override path, only macOS libraries.")
    for key, digest in hashes.items():
        print(digest, " ", key)


if __name__ == "__main__":
    verify(Path(sys.argv[1]), Path(sys.argv[2]))

