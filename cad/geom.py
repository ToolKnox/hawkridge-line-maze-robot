"""Small CadQuery helpers shared by the parts (assembly frame, mm)."""
import cadquery as cq


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def zcyl(x, y, z0, z1, d):
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def ycyl(x, z, y0, y1, d):
    y0, y1 = sorted((y0, y1))
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


def xcyl(y, z, x0, x1, d):
    x0, x1 = sorted((x0, x1))
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def hex_prism(x, y, z0, z1, af):
    """Hex prism with flats parallel to y (two flats face +-x)."""
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").polygon(6, af / 0.8660254).extrude(z1 - z0).translate((x, y, z0))


def sphere(x, y, z, d):
    return cq.Workplane("XY").sphere(d / 2).translate((x, y, z))


def plate_outline(x0, x1, y0, y1, chamfer, z0, z1):
    """Rectangle with 45 degree corner chamfers, extruded z0..z1."""
    c = chamfer
    pts = [(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c), (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))
