"""Verified local visuals for rabhishek100's SO-101 elbow rotation revision.

Run `python3 tools/lib/elbow_assets.py --fetch` once to populate build/elbow_src.
The pinned STL supplies the assembled positions of the four modified parts and
three STS3215 housings. No Python modules are downloaded from the project.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import tempfile
from urllib.request import urlopen
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "build/elbow_src"
REVISION = "4431247328acc333ab40fc4b202ffda1646660d0"
REPO = "rabhishek100/so101-6dof-and-extended-versions"
SOURCE = f"https://raw.githubusercontent.com/{REPO}/{REVISION}/"
PREFIX = "stl_files/so101_6dof/SO101_dof6_"
ASSEMBLY = PREFIX + "assembled_mod.stl"
PRINT = PREFIX + "modified_links_mod.stl"
SHA256 = {
    "README.md": "8b40f45aed7f69a126035da6cabee2db192712c0c0402f7d598deb993e810fbd",
    "LICENSE": "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
    ASSEMBLY: "2db40ab511135b516e41b3f890a614cee3ac2c372de51796cb9880429a5c1ffc",
    PRINT: "611fb6ee1156182181c56463e842049d967979363818610dbf8e7664704e6b9f",
    PREFIX + "assembled_mod.png": "bbaa6dc3737c131190a4c98574bdebbfe9d24f7fdb611f99acaa41c097e5656e",
    PREFIX + "modified_links_mod.png": "854ddb7c2c91fd67ae0a63baae65a9302f5b3bc2c9a40abfe0f5db20013de666",
}

# Shaft-face centres (mm) in the original STL, before the (Z, X, Y) remap.
# J2 and J3 are folded by -pi/2 in the reference assembly. J4 is the roll.
PIVOTS = {
    "upper_arm_link": (-17.0062, 119.4031, 151.5237),
    "lower_arm_link": (-15.4947, 148.0899, 39.0822),
    "elbow_roll_link": (3.9326, 147.6017, 116.4262),
}

# Zero-based, half-open triangle spans in the hash-checked assembly only. The
# printable STL holds the parts in print orientation, with no joint frames.
# Shells 1..4 in print-file order are the distal cap, upper, bracket and cradle.
PARTS = (
    ("upper_arm_link", "upper", 31408, 48172),
    ("lower_arm_link", "bracket", 1169683, 1194793),
    ("elbow_roll_link", "cradle", 1220259, 1230091),
    ("elbow_roll_link", "cap", 0, 11042),
    ("upper_arm_link", "servo_flex", 530384, 555940),
    ("lower_arm_link", "servo_roll", 1194793, 1220259),
    ("elbow_roll_link", "servo_pitch", 555940, 603216),
)
_FACET = np.dtype([("normal", "<f4", (3,)), ("xyz", "<f4", (3, 3)), ("attr", "<u2")])


def _checked(folder, name, download=False):
    path = folder / name
    if path.exists():
        if sha256(path.read_bytes()).hexdigest() != SHA256[name]:
            raise ValueError(f"Modified elbow asset: {path}")
        return path
    if not download:
        raise FileNotFoundError(f"{path} missing. Run python3 tools/lib/elbow_assets.py --fetch")
    path.parent.mkdir(parents=True, exist_ok=True)
    with urlopen(SOURCE + name, timeout=90) as response:
        data = response.read(64 * 1024 * 1024)
    if sha256(data).hexdigest() != SHA256[name]:
        raise ValueError(f"Unexpected source content: {name}")
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        candidate = Path(tmp) / path.name
        candidate.write_bytes(data)
        candidate.replace(path)
    return path


def fetch(*, root=ROOT):
    """Fetch only the fixed manifest when explicitly requested."""
    folder = Path(root) / "build/elbow_src"
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(lambda name: _checked(folder, name, True), SHA256))


def _unfold(links):
    # Undo the folded rotations in reverse order using the model's local axes.
    def turn(key):
        axis = np.fromstring(links[key].find("joint").attrib["axis"], sep=" ")
        return Rotation.from_rotvec(axis / np.linalg.norm(axis) * np.pi / 2).as_matrix()

    upper = turn("upper_arm_link")
    lower = turn("lower_arm_link") @ upper
    return {"upper_arm_link": upper, "lower_arm_link": lower, "elbow_roll_link": lower}


def _write_stl(path, facets, pivot, rotation):
    """Keep the original triangles but express them in joint-local SI coordinates."""
    out = facets.copy()
    # Cyclic permutation is right handed. Apply translation to vertices only.
    local = (facets["xyz"] - np.asarray(pivot))[:, :, [2, 0, 1]]
    out["xyz"] = local @ rotation.T * .001
    out["normal"] = facets["normal"][:, [2, 0, 1]] @ rotation.T
    with path.open("wb") as stream:
        stream.write(b"rabhishek100 SO101 4431247 Apache-2.0; extracted and transformed to metres".ljust(80))
        stream.write(len(out).to_bytes(4, "little"))
        out.tofile(stream)


def add_elbow_visuals(asset, outdir, mounts, *, root=ROOT):
    """Add four printed parts and three motors to each arm, without changing mass.

    mounts maps side to canonical body names (see PIVOTS). Both arms must share
    their local axes. The generated STL files are display meshes only.
    """
    folder = Path(root) / "build/elbow_src"
    source = _checked(folder, ASSEMBLY)
    license_path = _checked(folder, "LICENSE")
    data = np.memmap(source, mode="r", dtype=_FACET, offset=84)
    target = Path(outdir) / "meshes"
    target.mkdir(parents=True, exist_ok=True)
    (target / "ELBOW_LICENSE.txt").write_bytes(license_path.read_bytes())
    (target / "ELBOW_SOURCE.md").write_text(
        f"Source [SO-101 elbow rotation](https://github.com/{REPO}/blob/{REVISION}/{ASSEMBLY}) "
        "by rabhishek100. Apache-2.0. See ELBOW_LICENSE.txt.\n\n"
        "The elbow_*.stl display surfaces are extracted from the assembled model, "
        "unfolded into local joint frames and converted from millimetres to metres. "
        "No wiring, stock gripper or extended links are included.\n",
        encoding="utf-8",
    )
    rotations = _unfold(next(iter(mounts.values())))
    for links in mounts.values():
        for key, value in _unfold(links).items():
            if not np.allclose(value, rotations[key]):
                raise ValueError("inconsistent local elbow axes between arms")
    for link, piece, start, stop in PARTS:
        name = f"elbow_{piece}"
        _write_stl(target / f"{name}.stl", data[start:stop], PIVOTS[link], rotations[link])
        ET.SubElement(asset, "mesh", name=name, file=f"meshes/{name}.stl", inertia="shell")
        for side, links in mounts.items():
            color = ".83 .89 .94 1"
            if piece.startswith("servo"):
                color = ".115 .165 .22 1"
            elif piece in ("bracket", "cap"):
                color = ".07 .52 .55 1" if side == "left" else ".18 .36 .73 1"
            ET.SubElement(links[link], "geom", type="mesh", mesh=name, name=f"{side}_{name}_visual",
                          mass="0", group="2", contype="0", conaffinity="0", rgba=color)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fetch", action="store_true", help="download missing pinned CAD files")
    if parser.parse_args().fetch:
        fetch()
    for filename in SHA256:
        print("verified", _checked(SRC, filename))
