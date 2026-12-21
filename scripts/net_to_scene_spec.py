#!/usr/bin/env python3
"""Export the saved SUMO map and estimated footprints on the CPU-only laptop."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import warnings
import xml.etree.ElementTree as ET

from planar_geometry import PlanarGeometry, cross, polygon, polygons


ROOT = Path(__file__).resolve().parents[1]
ROAD_Z = 0.02
DEFAULT_HEIGHT_M = 12.0


def import_sumolib():
    try:
        import sumolib
    except ModuleNotFoundError:
        sumo_home = os.environ.get("SUMO_HOME", "/usr/share/sumo")
        tools = Path(sumo_home) / "tools"
        if not (tools / "sumolib").is_dir():
            raise ValueError("Install SUMO tools or set SUMO_HOME to the SUMO installation.")
        sys.path.insert(0, str(tools))
        import sumolib
    return sumolib


def read_network(path):
    sumolib = import_sumolib()
    xml = ET.parse(path)
    root = xml.getroot()
    left_hand = root.get("lefthand", "").lower() in {"true", "1"}
    if not left_hand:
        warnings.warn("The network does not declare lefthand=true. Check the --lefthand build flag.")
    location = root.find("location")
    raw_offset = location.get("netOffset") if location is not None else None
    offset = list(map(float, raw_offset.split(","))) if raw_offset else None
    if offset is None:
        warnings.warn("Missing <location netOffset>. Coordinates are kept as given, with offset recorded as null.")
    elif len(offset) != 2 or not all(map(math.isfinite, offset)):
        raise ValueError("Expected two finite coordinates in netOffset.")

    # SUMO 1.12's reader expects all four attributes when <location> exists.
    location_defaults = {"netOffset": "0,0", "convBoundary": "0,0,0,0",
                         "origBoundary": "0,0,0,0", "projParameter": "!"}
    if location is not None and any(key not in location.attrib for key in location_defaults):
        for key, value in location_defaults.items():
            location.attrib.setdefault(key, value)
        with tempfile.TemporaryDirectory() as tmp:
            repaired = Path(tmp) / "input.net.xml"
            xml.write(repaired, encoding="utf-8", xml_declaration=True)
            net = sumolib.net.readNet(str(repaired), withInternal=False)
    else:
        net = sumolib.net.readNet(str(path), withInternal=False)
    return net, offset, left_hand


def clean_points(raw, offset=(0, 0)):
    points = []
    for x, y in raw:
        point = (round(float(x) - offset[0], 6), round(float(y) - offset[1], 6))
        if not all(map(math.isfinite, point)):
            raise ValueError("Non-finite coordinate in campus geometry.")
        if not points or point != points[-1]:
            points.append(point)
    return points


def open_ring(points):
    return points[:-1] if points and points[-1] == points[0] else points


def signed_area2(ring):
    return sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(ring, ring[1:] + ring[:1]))


def export_buildings(data, geometry):
    buildings = []
    for record in data["buildings"]:
        ring = open_ring(clean_points(record.get("footprint", record.get("polygon", []))))
        if len(set(ring)) < 3 or abs(signed_area2(ring)) < 1e-6:
            raise ValueError(f"Building {record['id']} needs a non-empty footprint.")
        if signed_area2(ring) < 0:
            ring.reverse()
        index = {point: i for i, point in enumerate(ring)}
        surface = polygon(ring)
        if len(index) != len(ring) or len(list(geometry.valid_polygons(ring))) != 1:
            raise ValueError(f"Building {record['id']} needs a simple footprint polygon.")
        faces = [[index[p] for p in face] for face in geometry.triangulate(surface)]
        if len(faces) != len(ring) - 2:
            raise ValueError(f"Invalid building footprint triangulation for {record['id']}.")
        height = float(record.get("height_m", DEFAULT_HEIGHT_M))
        if not math.isfinite(height) or height <= 0:
            raise ValueError(f"Building {record['id']} needs a positive finite height_m.")
        buildings.append({
            "id": str(record["id"]),
            "name": record.get("name"),
            "footprint": ring,
            "footprint_faces": faces,
            "height_m": height,
            "source": "estimated",
            "footprint_basis": "Approximate outline traced from reference images; dimensions and position are estimates.",
            "height_basis": record.get("height_basis", "Assumed blockout height; no measured height supplied."),
        })
    return buildings


def make_obj(geometry, surfaces):
    points, index, faces = [], {}, []
    for surface in polygons(geometry.union(surfaces)):
        outline, *holes = surface["coordinates"]
        # Tiny enclosed slivers are seams in lane/junction handoffs.
        surface["coordinates"] = [outline, *(ring for ring in holes if abs(signed_area2(ring)) >= 0.04)]
        for triangle in geometry.triangulate(surface):
            triangle = [tuple(round(axis, 6) for axis in point) for point in triangle]
            if cross(*triangle) <= 1e-9:
                continue
            for point in triangle:
                if point not in index:
                    points.append(point)
                    index[point] = len(points)
            faces.append(tuple(index[point] for point in triangle))
    if not faces:
        raise ValueError("No non-degenerate roads or junction surfaces were triangulated.")
    lines = ["# Local ENU in metres, Z up", "o campus_asphalt"]
    lines.extend(f"v {x:.6f} {y:.6f} {ROAD_Z:.6f}" for x, y in points)
    lines.extend(f"f {a} {b} {c}" for a, b, c in faces)
    return ("\n".join(lines) + "\n").encode(), points, len(faces)


def atomic_write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        scratch = Path(tmp.name)
        try:
            tmp.write(data)
            tmp.close()
            scratch.chmod(0o644)
            scratch.replace(path)
        finally:
            scratch.unlink(missing_ok=True)


def export(args):
    net_digest = hashlib.sha256(args.net.read_bytes()).hexdigest()
    net, net_offset, left_hand = read_network(args.net)
    offset = net_offset or (0, 0)
    trace = json.loads(args.buildings.read_text()) if args.buildings else {"buildings": []}
    flags = {e["id"]: e.get("access_unverified") for e in trace.get("edges", [])}
    edges, junctions, surfaces = [], [], []
    with PlanarGeometry() as geometry:
        for edge in net.getEdges(withInternal=False):
            edge_id = edge.getID()
            if edge_id.startswith(":") or edge.getFunction() in {"internal", "crossing", "walkingarea"}:
                continue
            lanes = []
            for lane in edge.getLanes():
                shape = clean_points(lane.getShape(), offset)
                width = float(lane.getWidth())
                if len(shape) < 2 or not math.isfinite(width) or width <= 0:
                    raise ValueError(f"Lane {lane.getID()} has no usable shape or width.")
                lanes.append({"id": lane.getID(), "shape": shape, "width_m": width})
                surfaces.extend(polygons(geometry.lane_surface(shape, width)))
            edges.append({
                "id": edge_id, "from": edge.getFromNode().getID(), "to": edge.getToNode().getID(),
                "lanes": lanes, "access_unverified": flags.get(edge_id),
            })
        node_ids = {e[key] for e in edges for key in ("from", "to")}
        for node in net.getNodes():
            if node.getID() not in node_ids:
                continue
            ring = open_ring(clean_points(node.getShape(), offset))
            junctions.append({"id": node.getID(), "position": clean_points([node.getCoord()], offset)[0],
                              "footprint": ring})
            if len(set(ring)) >= 3:
                surfaces.extend(geometry.valid_polygons(ring))
        buildings = export_buildings(trace, geometry)
        obj, vertices, triangle_count = make_obj(geometry, surfaces)
    points = vertices + [p for b in buildings for p in b["footprint"]]
    east, north = zip(*points)
    bounds = [min(east), min(north), max(east), max(north)]
    spec = {
        "schema_version": 1,
        "coordinate_frame": {"name": "local ENU", "unit": "meter", "meters_per_unit": 1.0,
                             "x": "East", "y": "North", "z": "Up", "up_axis": "Z"},
        "sumo_net_offset": net_offset,
        "sumo_to_local_xy": "local_xy = sumo_xy - sumo_net_offset; zero assumed when missing",
        "left_hand_traffic": left_hand,
        "source_network": {"file": args.net.name, "sha256": net_digest},
        "scale_anchor": trace.get("scale_anchor"),
        "bounds_xy_m": bounds,
        "road_mesh": {
            "file": os.path.relpath(args.obj.resolve(), args.spec.resolve().parent),
            "z_m": ROAD_Z, "vertices": len(vertices), "triangles": triangle_count,
            "sha256": hashlib.sha256(obj).hexdigest(),
        },
        "edges": edges, "junctions": junctions, "buildings": buildings,
        "candidate_kiosks": [], "bays": [], "depot": None, "crowd_hotspots": [],
    }
    if hashlib.sha256(args.net.read_bytes()).hexdigest() != net_digest:
        raise ValueError("The SUMO network changed during export. Save your edits and run the exporter again.")
    atomic_write(args.obj, obj)
    atomic_write(args.spec, (json.dumps(spec, indent=2, allow_nan=False) + "\n").encode())
    print(f"{bounds[2]-bounds[0]:.2f} × {bounds[3]-bounds[1]:.2f} m (east × north)")
    print(f"{len(edges)} directed edges, {len(junctions)} junctions, {len(buildings)} estimated buildings")
    print(f"Asphalt: {len(vertices)} vertices, {triangle_count} triangles at Z={ROAD_Z:.2f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--net", type=Path, default=ROOT / "network/campus.net.xml")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--buildings", type=Path, default=ROOT / "network/campus_trace_spec.json")
    group.add_argument("--no-buildings", action="store_true")
    parser.add_argument("--spec", type=Path, default=ROOT / "network/campus_scene_spec.json")
    parser.add_argument("--obj", type=Path, default=ROOT / "isaac_sim/roads_base.obj")
    args = parser.parse_args()
    if args.no_buildings:
        args.buildings = None
    try:
        export(args)
    except (ValueError, KeyError, OSError, ET.ParseError) as exc:
        parser.exit(1, f"Export failed: {exc}\n")


if __name__ == "__main__":
    main()
