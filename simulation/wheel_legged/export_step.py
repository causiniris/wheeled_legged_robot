"""Tessellate the STEP assembly and assign its solid instances to robot links."""

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
from shutil import copyfile
import struct
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

HERE = Path(__file__).resolve().parent
CAD_DECK_ORIGIN_MM = np.array([-12.959792584, 1.471560536, 0.0])
DEFLECTION_MM = 0.10
ANGLE_RAD = 0.25
MAX_STL_FACES = 180_000
COLORS = {
    "frame": (0.54, 0.65, 0.69, 1),
    "leg": (0.27, 0.57, 0.68, 1),
    "metal": (0.69, 0.71, 0.72, 1),
    "motor": (0.26, 0.30, 0.35, 1),
    "servo": (0.22, 0.27, 0.32, 1),
    "board": (0.16, 0.39, 0.31, 1),
    "tire": (0.10, 0.12, 0.15, 1),
}


def name(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def walk(label, location, path):
    if XCAFDoc_ShapeTool.IsReference_s(label):
        referred = TDF_Label()
        if not XCAFDoc_ShapeTool.GetReferredShape_s(label, referred):
            raise ValueError(f"Missing definition for {name(label)}")
        placement = location.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
        yield from walk(referred, placement, (*path, name(label)))
    elif XCAFDoc_ShapeTool.IsAssembly_s(label):
        children = TDF_LabelSequence()
        XCAFDoc_ShapeTool.GetComponents_s(label, children, False)
        for index in range(1, children.Length() + 1):
            yield from walk(children.Value(index), location, path)
    else:
        shape = XCAFDoc_ShapeTool.GetShape_s(label)
        solids = TopExp_Explorer(shape, TopAbs_SOLID)
        while solids.More():
            yield (*path, name(label)), solids.Current().Moved(location)
            solids.Next()


def tessellate(solid):
    BRepMesh_IncrementalMesh(solid, DEFLECTION_MM, False, ANGLE_RAD, True)
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    chunks = []
    missing_faces = 0
    total_faces = 0
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        location = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(face, location)
        total_faces += 1
        if triangulation is not None and triangulation.NbTriangles():
            transform = location.Transformation()
            reverse = face.Orientation() == TopAbs_REVERSED
            if transform.IsNegative():
                reverse = not reverse
            vertices = np.array([
                triangulation.Node(i).Transformed(transform).Coord()
                for i in range(1, triangulation.NbNodes() + 1)
            ])
            indices = np.array([
                triangulation.Triangle(i).Get() for i in range(1, triangulation.NbTriangles() + 1)
            ]) - 1
            if reverse:
                indices = indices[:, (0, 2, 1)]
            chunks.append(vertices[indices])
        else:
            missing_faces += 1
        faces.Next()
    if not chunks:
        raise ValueError("A STEP solid has no surface triangles")
    xyz = np.concatenate(chunks) - CAD_DECK_ORIGIN_MM
    xyz = xyz[:, :, (0, 2, 1)]
    xyz[:, :, 1] *= -1
    area = np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0])
    xyz = xyz[np.einsum("ij,ij->i", area, area) > 1e-18]
    if not len(xyz):
        raise ValueError("A STEP solid has only degenerate triangles")
    return xyz * 0.001, total_faces, missing_faces


def assign(path, center):
    top, leaf = path[0], path[-1]
    side = "left" if center[1] > 0 else "right"
    branch = "front" if center[0] > 0 else "rear"
    if "智能车轮" in top:
        return f"{side}_wheel", "tire", True
    if "联轴器" in top:
        return f"{side}_wheel", "metal", False
    if top.startswith("2804+"):
        rotating = any(term in "/".join(path) for term in ("转子", "径向磁铁", "轴用卡簧"))
        if rotating:
            return f"{side}_wheel", "motor", False
        shade = "board" if "AS5600" in leaf or "~" in leaf else "motor"
        return f"{side}_front_shank", shade, False
    if "垫片" in top:
        return f"{side}_{branch}_thigh", "metal", False
    if top.startswith("大腿"):
        return f"{side}_{branch}_thigh", "leg", True
    if top.startswith("小腿"):
        return f"{side}_{branch}_shank", "leg", True
    if top.startswith("ST3215"):
        if leaf.startswith(("OUTPUTGEAR", "FK-AP-019")):
            return f"{side}_{branch}_thigh", "metal", False
        shade = "board" if "PCB" in leaf else "servo"
        return "base", shade, False
    if top.startswith(("固定舵机", "零部件4")):
        return "base", "frame", True
    raise ValueError(f"No articulated body assigned for STEP occurrence {path}")


def body_origins():
    root = ET.parse(HERE / "robot.xml").getroot().find("./worldbody/body")
    origins = {}

    def visit(body, origin):
        origins[body.attrib["name"]] = origin
        for child in body.findall("body"):
            visit(child, origin + np.fromstring(child.attrib["pos"], sep=" "))

    visit(root, np.zeros(3))
    return origins


def stl(xyz):
    # The mesh vertices retain the tessellated coordinates; face normals are regenerated at load.
    records = np.zeros(len(xyz), dtype=[("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])
    records["vertices"] = xyz
    return bytes(80) + struct.pack("<I", len(xyz)) + records.tobytes()


def export(source, destination):
    with TemporaryDirectory(prefix="wheel_legged_step_") as folder:
        ascii_path = Path(folder) / "assembly.step"
        copyfile(source, ascii_path)
        reader = STEPCAFControl_Reader()
        document = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
        if reader.ReadFile(str(ascii_path)) != IFSelect_RetDone or not reader.Transfer(document):
            raise ValueError("OpenCascade could not import the STEP assembly")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    groups = defaultdict(list)
    origins = body_origins()
    metadata = dict(source=source.name, sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    chord_mm=DEFLECTION_MM, angle_rad=ANGLE_RAD, solids=[], meshes=[])
    for root_index in range(1, roots.Length() + 1):
        for path, shape in walk(roots.Value(root_index), TopLoc_Location(), ()):
            xyz, faces, missing = tessellate(shape)
            vertices = xyz.reshape(-1, 3)
            lower, upper = vertices.min(axis=0), vertices.max(axis=0)
            body, shade, contact = assign(path, 0.5 * (lower + upper))
            part = len(metadata["solids"]) + 1
            key = (body, shade, part if contact else 0)
            groups[key].append(xyz - origins[body])
            metadata["solids"].append(dict(step_instance=path, body=body, triangles=len(xyz),
                                          faces=faces, untessellated_faces=missing,
                                          neutral_bounds_m=[lower.tolist(), upper.tolist()]))
            if part % 25 == 0:
                print(f"Tessellated {part} STEP solids", flush=True)
    if len(metadata["solids"]) != 235:
        raise ValueError(f"Expected this assembly's 235 solid instances, got {len(metadata['solids'])}")

    pending = destination.with_suffix(".zip.tmp")
    with ZipFile(pending, "w", compression=ZIP_DEFLATED, compresslevel=5) as archive:
        for (body, shade, contact_id), chunks in groups.items():
            geom = f"cad_{body}_{shade}_{contact_id}"
            if shade == "tire":
                geom = f"{body.split('_')[0]}_tire"
            xyz = np.concatenate(chunks)
            if contact_id and len(xyz) > MAX_STL_FACES:
                raise ValueError(f"Contact mesh {geom} exceeds the STL limit")
            for start in range(0, len(xyz), MAX_STL_FACES):
                chunk = xyz[start:start + MAX_STL_FACES]
                mesh_name = geom if len(xyz) <= MAX_STL_FACES else f"{geom}_{start // MAX_STL_FACES}"
                asset_name = mesh_name + ".stl"
                archive.writestr(asset_name, stl(chunk))
                metadata["meshes"].append(dict(geom=mesh_name, file=asset_name, body=body, color=COLORS[shade],
                                              contact=bool(contact_id), triangles=len(chunk)))
        archive.writestr("metadata.json", json.dumps(metadata, ensure_ascii=False, indent=2))
    pending.replace(destination)
    print(f"Saved {len(metadata['solids'])} solids in {len(metadata['meshes'])} meshes to {destination}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--output", type=Path, default=HERE / "cad_geometry.zip")
    args = parser.parse_args()
    export(args.step, args.output)


if __name__ == "__main__":
    main()
