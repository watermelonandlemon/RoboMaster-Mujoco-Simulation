"""Load the bundled XML and meshes without changing the working directory."""

import os
from pathlib import Path
from xml.etree import ElementTree

import mujoco


def load_scene(scene: Path) -> mujoco.MjModel:
    scene = scene.resolve()
    if os.name != "nt" or str(scene).isascii():
        return mujoco.MjModel.from_xml_path(str(scene))

    # Some Windows builds cannot open non-ASCII paths in the native XML
    # reader. Let Python read just the referenced files, keeping their names
    # relative to the XML so MuJoCo sees the same meshdir in its virtual FS.
    xml = scene.read_text(encoding="utf-8-sig")
    root = ElementTree.fromstring(xml)
    compiler = root.find("compiler")
    meshdir = Path(compiler.get("meshdir", "")) if compiler is not None else Path()
    assets = {}
    for mesh in root.findall("./asset/mesh[@file]"):
        key = meshdir / mesh.attrib["file"]
        assets[key.as_posix()] = (scene.parent / key).read_bytes()
    return mujoco.MjModel.from_xml_string(xml, assets=assets)
