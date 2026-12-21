#!/usr/bin/env python3
"""Build the generated static campus USD layers with Isaac Sim on ceam."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CAMERA = "/Campus/Overview"
ROADS_LAYER = Path("layers/roads_base.usd")
BUILDINGS_LAYER = Path("layers/buildings.usd")
MASTER = Path("campus_master.usd")
BUILDING_COLORS = [
    (0.42, 0.55, 0.66), (0.58, 0.49, 0.36), (0.52, 0.62, 0.51),
    (0.62, 0.49, 0.49), (0.52, 0.49, 0.64),
]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def finite_point(point, size):
    return len(point) == size and all(math.isfinite(value) for value in point)


def cross_xy(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def read_obj(path, expected):
    data = path.read_bytes()
    require(hashlib.sha256(data).hexdigest() == expected["sha256"],
            f"{path} differs from the export recorded in JSON. Re-export or copy both files together.")
    vertices, triangles = [], []
    for line in data.decode().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#") or fields[0] == "o":
            continue
        if fields[0] == "v":
            point = tuple(map(float, fields[1:]))
            require(finite_point(point, 3) and math.isclose(point[2], 0.02, abs_tol=1e-6),
                    "Road mesh vertices must be finite and at Z=0.02 m.")
            vertices.append(point)
        elif fields[0] == "f":
            face = tuple(int(value) - 1 for value in fields[1:])
            require(len(face) == 3 and len(set(face)) == 3, "Road faces must be triangles.")
            triangles.append(face)
        else:
            raise ValueError(f"Unexpected OBJ record: {fields[0]}")
    require(vertices and triangles, "Road mesh is empty.")
    require(len(vertices) == expected["vertices"] and len(triangles) == expected["triangles"],
            "Road mesh counts differ from JSON.")
    require(expected["z_m"] == 0.02, "Expected a +0.02 m road height.")
    for face in triangles:
        require(all(0 <= i < len(vertices) for i in face), "OBJ face index is out of range.")
        require(cross_xy(*(vertices[i] for i in face)) > 0, "OBJ face is degenerate or faces down.")
    return vertices, triangles


def validate_inputs(spec_path):
    data = spec_path.read_bytes()
    spec = json.loads(data)
    frame = spec["coordinate_frame"]
    require(spec["schema_version"] == 1 and frame["meters_per_unit"] == 1.0
            and (frame["x"], frame["y"], frame["z"], frame["up_axis"]) == ("East", "North", "Up", "Z"),
            "Expected schema 1, local ENU metres with Z up.")
    offset = spec["sumo_net_offset"]
    require(offset is None or finite_point(offset, 2), "SUMO net offset is malformed.")
    for field in ("candidate_kiosks", "bays", "crowd_hotspots"):
        require(spec[field] == [], f"{field} must stay empty in Stage 1.")
    require(spec["depot"] is None, "depot must stay null in Stage 1.")
    bounds = spec["bounds_xy_m"]
    require(finite_point(bounds, 4) and bounds[0] < bounds[2] and bounds[1] < bounds[3],
            "Campus bounds are invalid.")

    def near_geometry(point, margin):
        return (finite_point(point, 2)
                and bounds[0] - margin <= point[0] <= bounds[2] + margin
                and bounds[1] - margin <= point[1] <= bounds[3] + margin)

    ids = {}
    for group in ("edges", "junctions", "buildings"):
        records = spec[group]
        ids[group] = {item["id"] for item in records}
        require(len(ids[group]) == len(records), f"Duplicate IDs in {group}.")
    require(spec["edges"] and spec["junctions"], "No roads or junctions in the export.")
    lane_ids = set()
    for edge in spec["edges"]:
        require(not edge["id"].startswith(":") and edge["lanes"]
                and {edge["from"], edge["to"]} <= ids["junctions"],
                f"Invalid road edge {edge['id']}.")
        for lane in edge["lanes"]:
            shape, width = lane["shape"], lane["width_m"]
            require(lane["id"] not in lane_ids and math.isfinite(width) and width > 0
                    and len(shape) >= 2 and all(near_geometry(p, 0.05) for p in shape)
                    and all(a != b for a, b in zip(shape, shape[1:])),
                    f"Invalid lane shape, width or ID for {lane['id']}.")
            lane_ids.add(lane["id"])
    for junction in spec["junctions"]:
        require(near_geometry(junction["position"], 0.05)
                and all(near_geometry(p, 0.05) for p in junction["footprint"]),
                f"Junction {junction['id']} falls outside the map.")
    building_points = []
    for building in spec["buildings"]:
        ring, faces, height = building["footprint"], building["footprint_faces"], building["height_m"]
        require(building["source"] == "estimated" and math.isfinite(height) and height > 0
                and len(ring) >= 3 and len(faces) == len(ring) - 2
                and all(near_geometry(p, 1e-6) for p in ring),
                f"Invalid estimated blockout for {building['id']}.")
        for face in faces:
            require(len(face) == 3 and all(isinstance(i, int) and 0 <= i < len(ring) for i in face)
                    and cross_xy(*(ring[i] for i in face)) > 0,
                    f"Invalid footprint face for {building['id']}.")
        building_points.extend(ring)
    mesh = spec["road_mesh"]
    path = (spec_path.parent / mesh["file"]).resolve()
    points, faces = read_obj(path, mesh)
    east, north = zip(*([p[:2] for p in points] + building_points))
    actual = [min(east), min(north), max(east), max(north)]
    require(all(math.isclose(a, b, rel_tol=0, abs_tol=1e-6) for a, b in zip(bounds, actual)),
            "Declared campus bounds differ from the OBJ and building footprints.")
    print(f"{bounds[2]-bounds[0]:.2f} × {bounds[3]-bounds[1]:.2f} m (east × north)")
    print(f"{len(ids['edges'])} directed edges, {len(lane_ids)} lanes, "
          f"{len(ids['junctions'])} junctions, {len(ids['buildings'])} estimated buildings")
    print(f"Validated {len(faces)} road triangles, ENU frame, bounds and input checksums.", flush=True)
    return spec, points, faces, hashlib.sha256(data).hexdigest()


def new_stage(path, root_path):
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root_path).GetPrim())
    return stage


def add_mesh(stage, path, points, faces, color, collide=False):
    from pxr import Gf, UsdGeom, UsdPhysics

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
    mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    axes = list(zip(*points))
    mesh.CreateExtentAttr([Gf.Vec3f(*(min(a) for a in axes)), Gf.Vec3f(*(max(a) for a in axes))])
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
    return mesh.GetPrim()


def marking_mesh(spec):
    points, faces = [], []
    z = spec["road_mesh"]["z_m"] + 0.004
    for edge in spec["edges"]:
        for lane in edge["lanes"]:
            shape = lane["shape"]
            lengths = [math.dist(a, b) for a, b in zip(shape, shape[1:])]
            end = sum(lengths) - 1.2
            dash, along = 1.2, 0.0
            for a, b, length in zip(shape, shape[1:], lengths):
                dx, dy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
                nx, ny = -dy * 0.045, dx * 0.045
                while dash < min(along + length, end):
                    start = max(dash, along) - along
                    stop = min(dash + 1.2, along + length, end) - along
                    if stop - start > 0.015:
                        x, y = a[0] + start * dx, a[1] + start * dy
                        u, v = a[0] + stop * dx, a[1] + stop * dy
                        first = len(points)
                        points.extend([(x - nx, y - ny, z), (u - nx, v - ny, z),
                                       (u + nx, v + ny, z), (x + nx, y + ny, z)])
                        faces.append(tuple(range(first, first + 4)))
                    if dash + 1.2 > along + length:
                        break
                    dash += 3.6
                along += length
    return points, faces


def write_roads(path, spec, vertices, triangles):
    from pxr import Gf, UsdGeom, UsdPhysics

    stage = new_stage(path, "/RoadsBase")
    xmin, ymin, xmax, ymax = spec["bounds_xy_m"]
    ground = UsdGeom.Cube.Define(stage, "/RoadsBase/Ground")
    ground.CreateSizeAttr(1.0)
    ground.AddTranslateOp().Set(Gf.Vec3d((xmin + xmax) / 2, (ymin + ymax) / 2, -0.10))
    ground.AddScaleOp().Set(Gf.Vec3f(xmax - xmin + 40, ymax - ymin + 40, 0.20))
    ground.CreateDisplayColorAttr([Gf.Vec3f(0.28, 0.33, 0.27)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim()).CreateCollisionEnabledAttr(True)
    add_mesh(stage, "/RoadsBase/Asphalt", vertices, triangles, (0.055, 0.061, 0.068), collide=True)
    points, faces = marking_mesh(spec)
    if points:
        add_mesh(stage, "/RoadsBase/LaneCenterMarkings", points, faces, (0.32, 0.32, 0.28))
    stage.GetRootLayer().documentation = "Generated Stage 1 road, junction and ground geometry."
    stage.GetRootLayer().Save()


def write_buildings(path, spec):
    from pxr import Sdf

    stage = new_stage(path, "/Buildings")
    used_names = set()
    for number, building in enumerate(spec["buildings"]):
        name = re.sub(r"[^A-Za-z0-9_]", "_", building["id"])
        if not name or name[0].isdigit():
            name = "Building_" + name
        while name in used_names:
            name += "_"
        used_names.add(name)
        ring = building["footprint"]
        n, height = len(ring), building["height_m"]
        points = [(x, y, z) for z in (0.0, height) for x, y in ring]
        roof = [tuple(n + i for i in f) for f in building["footprint_faces"]]
        floor = [tuple(reversed(f)) for f in building["footprint_faces"]]
        walls = [(i, (i+1) % n, (i+1) % n + n, i+n) for i in range(n)]
        prim = add_mesh(stage, f"/Buildings/{name}", points, roof + floor + walls,
                        BUILDING_COLORS[number % len(BUILDING_COLORS)], collide=True)
        prim.SetDisplayName(building["name"] or building["id"])
        prim.CreateAttribute("campus:buildingId", Sdf.ValueTypeNames.String, custom=True).Set(building["id"])
        prim.CreateAttribute("campus:source", Sdf.ValueTypeNames.String, custom=True).Set("estimated")
        prim.CreateAttribute("campus:heightM", Sdf.ValueTypeNames.Double, custom=True).Set(height)
    stage.GetRootLayer().documentation = "Estimated Stage 1 building footprints and assumed blockout heights."
    stage.GetRootLayer().Save()


def write_master(path, spec, digest):
    from pxr import Gf, UsdGeom, UsdLux

    stage = new_stage(path, "/Campus")
    for name, relative_path, source_prim in (
        ("Roads", ROADS_LAYER, "/RoadsBase"), ("Buildings", BUILDINGS_LAYER, "/Buildings"),
    ):
        slot = UsdGeom.Xform.Define(stage, f"/Campus/{name}")
        slot.GetPrim().GetReferences().AddReference(relative_path.as_posix(), source_prim)
    sky = UsdLux.DomeLight.Define(stage, "/Campus/Sky")
    sky.CreateIntensityAttr(250.0)
    sun = UsdLux.DistantLight.Define(stage, "/Campus/Sun")
    sun.CreateIntensityAttr(1500.0)
    sun.CreateAngleAttr(0.55)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(32.0, -24.0, 0.0))

    xmin, ymin, xmax, ymax = spec["bounds_xy_m"]
    width, height = xmax - xmin, ymax - ymin
    max_roof = max((b["height_m"] for b in spec["buildings"]), default=0)
    camera_z = max_roof + max(width, height)
    view_width = 1.15 * max(width, height * 16 / 9)
    camera = UsdGeom.Camera.Define(stage, CAMERA)
    camera.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
    camera.CreateHorizontalApertureAttr(view_width * 10)
    camera.CreateVerticalApertureAttr(view_width / (16 / 9) * 10)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.1, camera_z + 100))
    # With no rotation a USD camera looks down -Z with +Y at the top.
    camera.AddTranslateOp().Set(Gf.Vec3d((xmin + xmax) / 2, (ymin + ymax) / 2, camera_z))
    layer = stage.GetRootLayer()
    layer.documentation = "Generated Stage 1 baseline. Compose later stages in separate USD files."
    layer.customLayerData = {"sceneSpecSha256": digest, "coordinateFrame": "local ENU, metres, Z-up",
                             "sumoNetOffset": json.dumps(spec["sumo_net_offset"])}
    layer.Save()


def check_stage(path, digest, building_count):
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.Open(str(path))
    require(stage and UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
            and UsdGeom.GetStageMetersPerUnit(stage) == 1.0, "USD stage settings are invalid.")
    require(stage.GetRootLayer().customLayerData.get("sceneSpecSha256") == digest,
            "Existing Stage 1 USD was generated from different inputs. Use --rebuild to refresh Stage 1.")
    require(bool(UsdGeom.Camera.Get(stage, CAMERA)), "Overview camera did not compose.")
    buildings = stage.GetPrimAtPath("/Campus/Buildings")
    require(buildings and len(buildings.GetChildren()) == building_count, "Building reference did not compose.")
    colliders = [stage.GetPrimAtPath("/Campus/Roads/Ground"), stage.GetPrimAtPath("/Campus/Roads/Asphalt")]
    colliders.extend(buildings.GetChildren())
    require(all(prim and prim.HasAPI(UsdPhysics.CollisionAPI) for prim in colliders),
            "A required static collider did not compose.")


def build(output, validated, rebuild):
    spec, points, triangles, digest = validated
    master = output / MASTER
    files = (ROADS_LAYER, BUILDINGS_LAYER, MASTER)
    existing = [relative for relative in files if (output / relative).exists()]
    if existing and not rebuild:
        require(len(existing) == len(files), "Stage 1 output is incomplete. Use --rebuild to regenerate it.")
        check_stage(master, digest, len(spec["buildings"]))
        print(f"Verified existing Stage 1 baseline at {master}", flush=True)
        return master
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".stage1-", dir=output) as temporary:
        work = Path(temporary)
        (work / "layers").mkdir()
        write_roads(work / ROADS_LAYER, spec, points, triangles)
        write_buildings(work / BUILDINGS_LAYER, spec)
        write_master(work / MASTER, spec, digest)
        check_stage(work / MASTER, digest, len(spec["buildings"]))
        for relative in files:
            target = output / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            (work / relative).chmod(0o444)
            (work / relative).replace(target)
    print(f"Built read-only Stage 1 USD at {master}", flush=True)
    return master


def start_isaac(headless):
    from isaacsim.simulation_app import SimulationApp

    return SimulationApp({"headless": headless, "multi_gpu": False, "active_cuda_gpus": [0],
                          "physics_gpu": 0})


def build_headless(args, validated):
    # Standalone OpenUSD needs neither a renderer nor a second livestream session.
    try:
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
    except ImportError:
        # Some Isaac installs make USD bindings available only after Kit starts.
        app = start_isaac(headless=True)
        try:
            build(args.output, validated, args.rebuild)
        finally:
            app.close()
    else:
        build(args.output, validated, args.rebuild)


def build_and_open(args, validated):
    require(not sys.platform.startswith("linux") or os.environ.get("DISPLAY"),
            "--open needs a local X display. Use --headless and open the USD in the livestream.")
    app = start_isaac(headless=False)
    try:
        from omni.kit.viewport.utility import get_active_viewport

        stage = build(args.output, validated, args.rebuild)
        require(app.context.open_stage(str(stage)), f"Isaac Sim could not open {stage}.")
        app.update()
        viewport = get_active_viewport()
        if viewport is not None:
            viewport.camera_path = CAMERA
        while app.is_running():
            app.update()
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, default=ROOT / "network/campus_scene_spec.json")
    parser.add_argument("--output", type=Path, default=HERE)
    launch = parser.add_mutually_exclusive_group()
    launch.add_argument("--dry-run", action="store_true", help="Validate local inputs without importing pxr or Isaac Sim.")
    launch.add_argument("--headless", action="store_true", help="Build without a window (the default).")
    launch.add_argument("--open", action="store_true", help="Build and open in Isaac Sim on a local display.")
    parser.add_argument("--rebuild", action="store_true", help="Explicitly replace the generated Stage 1 baseline.")
    args = parser.parse_args()
    args.output = args.output.resolve()
    try:
        validated = validate_inputs(args.spec.resolve())
        if args.dry_run:
            print("Dry run passed. No USD files were written.")
        elif args.open:
            build_and_open(args, validated)
        else:
            build_headless(args, validated)
    except (ValueError, KeyError, IndexError, TypeError, RuntimeError, OSError, ImportError) as exc:
        parser.exit(1, f"Stage 1 failed: {exc}\n")


if __name__ == "__main__":
    main()
