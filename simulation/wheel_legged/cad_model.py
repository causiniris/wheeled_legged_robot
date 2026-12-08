"""Use STEP-derived surface meshes on the articulated MJCF joint tree."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import mujoco

HERE = Path(__file__).resolve().parent


def load_model():
    root = ET.parse(HERE / "robot.xml").getroot()
    bodies = {body.attrib["name"]: body for body in root.findall(".//body")}
    for body in bodies.values():
        for geom in list(body.findall("geom")):
            if geom.get("name") == "battery":
                continue
            if body.get("name").endswith("_wheel"):
                body.remove(geom)
                continue
            # Keep the existing mass contributions until measured part inertias are available.
            geom.set("group", "5")
            geom.set("rgba", "0 0 0 0")
            geom.set("contype", "0")
            geom.set("conaffinity", "0")

    archive_path = HERE / "cad_geometry.zip"
    if not archive_path.is_file():
        raise FileNotFoundError("Missing cad_geometry.zip. Use export_step.py with the source STEP.")
    assets = {}
    with ZipFile(archive_path) as archive:
        manifest = json.loads(archive.read("metadata.json"))
        for mesh in manifest["meshes"]:
            name = mesh["geom"]
            filename = mesh["file"]
            assets[filename] = archive.read(filename)
            ET.SubElement(root.find("asset"), "mesh", name=name, file=filename)
            rgba = " ".join(str(channel) for channel in mesh["color"])
            ET.SubElement(bodies[mesh["body"]], "geom", name=name, type="mesh", mesh=name,
                          mass="0", rgba=rgba, contype="2" if mesh["contact"] else "0",
                          conaffinity="1" if mesh["contact"] else "0")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
