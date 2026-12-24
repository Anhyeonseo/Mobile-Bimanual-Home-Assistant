"""Offline ParaFlex rigid visuals and conservative primitive collision proxies.

Source meshes remain unchanged in the ignored build cache and local replay.
The simulator consumes numeric data and XML only. Downloaded scripts are
references for dimensions and model provenance and are never executed.
"""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import tempfile
from urllib.request import urlopen
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "build/paraflex_src"
REVISION = "1f6a93697720b8a239140b998c061faa5455a0cc"
UPSTREAM = "https://raw.githubusercontent.com/FrederikHasecke/paraflex-gripper/"
ASSETS = "simulation/assets/"
SHA256 = {
    "LICENSE": "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
    "NOTICE": "ef8f0669949b4784dbb6414fb37505ed9d5a7e0fd4ac23f644e618daba4279a3",
    "README.md": "9bc026b02cc62f891bbed7e83e4a1bb82e145425e077bf4addd8d08699e4ee8b",
    "STL/Gripper_Gear.stl.changes.md": "09a1aa964b70653e5122b632ab243a22b1e423e52a1218a792b829ddebb68af6",
    "STL/SO-ARM101_camera_wrist_mount.stl.changes.md": "df99c4dfcd1c77f58ef092aea9b8f97add1f52b405d54840baf1589c98d18b11",
    "STL/paraflex-body.stl.changes.md": "9fcd1309ca9894de208db507a620f36c2c9d577b98789972f775d47a2cfc3990",
    "STL/paraflex-fin_holder.stl.changes.md": "f2872aac33a28e221a6d60a6b8c88dbbe62bea1815609b79866eabd961c1d28e",
    "STL/soft_fin.stl.changes.md": "e6a7d5a9e2b947867ea7632a9120f1d5c8c148de8884783c54724ab16bd88816",
    "docs/ATTRIBUTION.md": "41b9a47e1d61c79e2720b85a5673329a4cac0c73a963f21b9483113359b60545",
    "simulation/README.md": "6b40d948878fd717e06fafbbc051303321787c702bcdaec3dbd2e22bba840334",
    "simulation/assets/paraflex/body.stl": "4454bcb3ea0ac6139753bab173e7e06d3bab144beb62fc15c759a3b4f94b2c18",
    "simulation/assets/paraflex/body.stl.changes.md": "e2de4e34f2ba0f45620ed4117cf2e64a976fe22ccebeefe665f1a060ffeb31b9",
    "simulation/assets/paraflex/camera_mount.stl": "c396e26bb69a56a3a07deaca95c215fd4c9bbe0898b517997b9e26cff3f85132",
    "simulation/assets/paraflex/camera_mount.stl.changes.md": "c14c66a8d31b1690a23b14887443fdc1d1eab54881bd1ba75bf6a2fe82984ca8",
    "simulation/assets/paraflex/finger_carrier.stl": "c8fbfe48684f58a99de129d48375568725381b4bbff83b651c7da1359a6f2654",
    "simulation/assets/paraflex/finger_carrier.stl.changes.md": "18e450c175d49c86792430bfd77c3ade5b04e0be50fe8d05b1f1e7ff5f437346",
    "simulation/assets/paraflex/pinion.stl": "1f24990756530a21e8f46ab14a7938a8d36a95ed56f1dd76e6191a6f65c597a4",
    "simulation/assets/paraflex/pinion.stl.changes.md": "8b703684ab6a5b982ab132fd41e84d024e975ea4562189f24a5c479e590202f0",
    "simulation/assets/paraflex/servo_pose.json": "43d70ab254478a81831fd90c79df6cb2be344287cca52d852fa959ed303cf81d",
    "simulation/assets/paraflex/soft_fin.stl": "b0c1465ba4e7b8490b024668fc90e762115e05e03fc0e09f31cdb42d86f63bd0",
    "simulation/assets/paraflex/soft_fin.stl.changes.md": "e963d210e3a2df33bfeac420e32def38857a945e92022225cdaa559708573d81",
    "simulation/assets/paraflex/soft_fin_root.stl": "b79908a58359b8902e8049fb3534471c87a90ef9fe84bc5d56700045194015ef",
    "simulation/assets/so101/SOURCE.md": "9615e8cc921cb3e83e6bb296bdf52eec8b53c70efdf4c843687cecee7c0c349b",
    "simulation/assets/so101/sts3215_03a_v1.stl": "a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0",
    "simulation/assets/so101/wrist_camera_so101_v1.stl": "1147857bb136876c81f98d18b533342bae2383f0e23bec216064c9f093bd3577",
    "simulation/paraflex_gripper_test.xml": "7aebf0f7b1197f58beaf8571eae4c5591ef71c0b5aa09004af33f50cb70053a7",
    "simulation/tools/build_models.py": "1598c1e1a567c7eb91d22a64373ebcd91068e5d0b9ea4a1dd339386b8becb000",
    "simulation/tools/fin_ray.py": "3b21a812a545146ff51110366d241299a849201ad559ae307c98a1b0e83f3234",
}


def _read(name):
    path = SRC / name
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing. Run python3 tools/lib/paraflex_assets.py")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != SHA256[name]:
        raise ValueError(f"Unexpected ParaFlex source content in {path}")
    return data


def _fetch_file(name):
    target = SRC / name
    if target.exists():
        _read(name)
        return
    with urlopen(UPSTREAM + REVISION + "/" + name, timeout=40) as response:
        data = response.read(2_000_000)
    if hashlib.sha256(data).hexdigest() != SHA256[name]:
        raise ValueError(f"Unexpected ParaFlex download for {name}")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as f:
        f.write(data)
    Path(f.name).replace(target)


def fetch():
    """Explicit setup only. A complete, valid cache needs no network."""
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(_fetch_file, SHA256))
    return SRC


def _vec(values):
    return " ".join(f"{v:.12g}" for v in values)


def _attach_assets(asset, outdir):
    if asset.find("mesh[@name='pf_body']") is not None:
        return
    # Copy notices alongside the original files in their upstream hierarchy.
    # Include the Fin Ray and soft-fin-root notices for the compliant variant.
    pack = Path("meshes/paraflex")
    for name in SHA256:
        if name.endswith((".md", ".stl", ".json")) or name in ("NOTICE", "LICENSE"):
            if name.endswith(("camera_mount.stl", "wrist_camera_so101_v1.stl")):
                continue
            dest = outdir / pack / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(_read(name))
    for part in ("body", "pinion", "finger_carrier", "servo"):
        raw = "so101/sts3215_03a_v1.stl" if part == "servo" else f"paraflex/{part}.stl"
        scale = "1 1 1" if part == "servo" else ".001 .001 .001"
        ET.SubElement(asset, "mesh", name="pf_" + part, file=(pack / ASSETS / raw).as_posix(),
                      scale=scale, inertia="shell")


def _mesh(body, name, part, pos, color, quat="1 0 0 0"):
    ET.SubElement(body, "geom", name=name, type="mesh", mesh="pf_" + part,
                  pos=_vec(pos), quat=quat, rgba=color, group="2", mass="0",
                  contype="0", conaffinity="0")


def _box(parent, name, center, half, mount_x):
    geom = parent.find(f"geom[@name='{name}']")
    if geom is None or geom.get("type") != "box":
        raise ValueError(f"Missing ParaFlex proxy {name}")
    # Millimetres from the rear lip. Keep the original inertial mass.
    x, y, z = center
    geom.attrib.update(pos=_vec((mount_x + x*.001, y*.001, z*.001)),
                       size=_vec(v*.001 for v in half), rgba="0 0 0 0", group="3")
    return geom


def add_visuals(asset, roll, jaws, side, outdir, mount_x):
    """Attach in the +X-forward mount frame without moving the slide bodies.

    The CAD has both racks attached to their finger carriers. Its exported
    fin tips lie at ±22.92 mm. At q=0 move the carriers inward, then mirror
    the second assembly by a half-turn about the pinion axis. The pinion
    itself is a static visual as in the upstream simulation.
    """
    _attach_assets(asset, Path(outdir))
    base = (mount_x + .029725, -.0000103, -.035191)
    accent = ".055 .39 .47 1" if side == "left" else ".18 .33 .72 1"
    _mesh(roll, side+"_pf_body", "body", base, ".87 .91 .94 1")
    _mesh(roll, side+"_pf_pinion", "pinion", base, ".87 .62 .27 1")
    # servo_pose.json places raw metre coordinates at [z, -y, x] + t.
    _mesh(roll, side+"_pf_servo", "servo",
          (base[0]-.0016431, base[1], base[2]+.0225957),
          ".125 .155 .19 1", "0 .70710678118655 0 .70710678118655")

    # The rear housing surrounds the servo. Only the transverse rail spans
    # the full 106 mm width. Its end at x=57.7 leaves space for the slides.
    _box(roll, side+"_wrist_roll_housing", (21.95, 0, -6.8), (21.95, 17, 30.3), mount_x)
    _box(roll, side+"_rail", (50.8, 0, 0), (6.9, 53, 23.4), mount_x)
    for jaw, suffix, sign in zip(jaws, "ab", (1, -1), strict=True):
        _mesh(jaw, side+"_pf_carrier_"+suffix, "finger_carrier",
              (base[0], sign*(base[1]-.02292), sign*base[2]), accent,
              "1 0 0 0" if sign > 0 else "0 1 0 0")
        # Omit the internal meshing teeth from contact. The outside of the
        # holder occupies x=58..73.65 and y=2.55..29.78 at zero opening.
        carrier = _box(jaw, side+"_jaw_"+suffix+"_carriage",
                       (65.825, sign*16.165, 0), (7.825, 13.615, 19.4), mount_x)
        # Same category as the upstream carriers. The fins use bits 4 and 8.
        carrier.attrib.update(contype="16", conaffinity="3")


if __name__ == "__main__":
    print(fetch())
