"""CPU-only GEOS 3.10+ operations for buffering and triangulating a campus plan."""

from contextlib import ExitStack
import ctypes as C
from ctypes.util import find_library
import json


def polygon(ring):
    return {"type": "Polygon", "coordinates": [list(ring) + [ring[0]]]}


def cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def polygons(geometry):
    kind = geometry["type"]
    if kind == "Polygon" and geometry["coordinates"]:
        yield geometry
    elif kind == "MultiPolygon":
        for rings in geometry["coordinates"]:
            yield {"type": "Polygon", "coordinates": rings}
    elif kind == "GeometryCollection":
        for child in geometry["geometries"]:
            yield from polygons(child)


class PlanarGeometry(ExitStack):
    """Wrap the system GEOS C API, without a Python wheel or GPU runtime."""

    def __enter__(self):
        library = find_library("geos_c")
        if not library:
            raise ValueError("GEOS 3.10+ is required on the laptop (Ubuntu: libgeos-c1v5).")
        self.lib = C.CDLL(library)
        pointer, integer, double = C.c_void_p, C.c_int, C.c_double

        def bind(name, result, *arguments):
            try:
                func = getattr(self.lib, name)
            except AttributeError as exc:
                raise ValueError(f"GEOS 3.10+ is required (missing {name}).") from exc
            func.restype, func.argtypes = result, list(arguments)
            return func

        self._finish = bind("GEOS_finish_r", None, pointer)
        self._destroy = bind("GEOSGeom_destroy_r", None, pointer, pointer)
        self._free = bind("GEOSFree_r", None, pointer, pointer)
        self._read = bind("GEOSGeoJSONReader_readGeometry_r", pointer, pointer, pointer, C.c_char_p)
        self._write = bind("GEOSGeoJSONWriter_writeGeometry_r", pointer, pointer, pointer, pointer, integer)
        self._buffer = bind("GEOSBufferWithStyle_r", pointer, pointer, pointer, double,
                            integer, integer, integer, double)
        self._union = bind("GEOSUnaryUnion_r", pointer, pointer, pointer)
        self._precision = bind("GEOSGeom_setPrecision_r", pointer, pointer, pointer, double, integer)
        self._simplify = bind("GEOSTopologyPreserveSimplify_r", pointer, pointer, pointer, double)
        self._valid = bind("GEOSMakeValid_r", pointer, pointer, pointer)
        self._triangles = bind("GEOSConstrainedDelaunayTriangulation_r", pointer, pointer, pointer)
        create_reader = bind("GEOSGeoJSONReader_create_r", pointer, pointer)
        create_writer = bind("GEOSGeoJSONWriter_create_r", pointer, pointer)
        destroy_reader = bind("GEOSGeoJSONReader_destroy_r", None, pointer, pointer)
        destroy_writer = bind("GEOSGeoJSONWriter_destroy_r", None, pointer, pointer)
        self.ctx = bind("GEOS_init_r", pointer)()
        if not self.ctx:
            raise ValueError("Could not initialize GEOS.")
        self.callback(self._finish, self.ctx)
        self.reader = create_reader(self.ctx)
        self.callback(destroy_reader, self.ctx, self.reader)
        self.writer = create_writer(self.ctx)
        self.callback(destroy_writer, self.ctx, self.writer)
        return self

    def read(self, geometry):
        handle = self._read(self.ctx, self.reader, json.dumps(geometry).encode())
        if not handle:
            raise ValueError(f"GEOS could not read {geometry['type']}.")
        self.callback(self._destroy, self.ctx, handle)
        return handle

    def convert(self, operation, handle, *args):
        result = operation(self.ctx, handle, *args)
        if not result:
            raise ValueError(f"{operation.__name__} failed on the campus geometry.")
        try:
            data = self._write(self.ctx, self.writer, result, -1)
            if not data:
                raise ValueError("Could not serialize GEOS geometry.")
            try:
                return json.loads(C.string_at(data))
            finally:
                self._free(self.ctx, data)
        finally:
            self._destroy(self.ctx, result)

    def lane_surface(self, shape, width):
        line = self.read({"type": "LineString", "coordinates": shape})
        # 1.5 cm extra on either side closes seams from SUMO coordinate rounding.
        return self.convert(self._buffer, line, width / 2 + 0.015, 6, 2, 1, 2.0)

    def valid_polygons(self, ring):
        return polygons(self.convert(self._valid, self.read(polygon(ring))))

    def union(self, surfaces):
        collection = self.read({"type": "GeometryCollection", "geometries": surfaces})
        joined = self.convert(self._union, collection)
        # Close small gaps where lane buffers meet rounded junction corners.
        expanded = self.convert(self._buffer, self.read(joined), 0.04, 4, 2, 1, 2.0)
        joined = self.convert(self._buffer, self.read(expanded), -0.04, 4, 2, 1, 2.0)
        joined = self.convert(self._simplify, self.read(joined), 0.01)
        # Remove sub-millimetre slivers that cannot survive USD float vertices.
        return self.convert(self._precision, self.read(joined), 0.002, 0)

    def triangulate(self, surface):
        triangles = self.convert(self._triangles, self.read(surface))
        for part in polygons(triangles):
            triangle = [tuple(p) for p in part["coordinates"][0][:-1]]
            if len(triangle) != 3:
                raise ValueError("GEOS returned a non-triangular face.")
            area2 = cross(*triangle)
            if abs(area2) > 1e-10:
                yield triangle if area2 > 0 else triangle[::-1]
