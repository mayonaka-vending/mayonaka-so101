"""Build motion and fault scenes using only geometry and starting parameters."""
import math
from xml.etree import ElementTree as et


def vec(values):
    return " ".join(str(float(v)) for v in values)


def vectors(config):
    return {key: vec(values) for key, values in config.items()}


def add_part(root, world, cfg):
    part = et.SubElement(world, "body", name="TC", pos=vec(cfg["pos"]), quat=vec(cfg["quat"]))
    et.SubElement(part, "freejoint", name="FC")
    contact = dict(friction=vec([cfg["friction"], .01, .001]), rgba=".9 .5 .1 1",
                   solref=".004 1", solimp=".99 .999 .0005", solmix="1000000")
    outer, inner = cfg["radius"], cfg["bore_radius"]
    h, mass, n = cfg["half_height"], cfg["mass"], cfg["segments"]
    if n == 1:
        et.SubElement(part, "geom", name="GC", type="cylinder", size=vec([outer, h]),
                      mass=str(mass), **contact)
        return

    # Inscribe the outside polygon and circumscribe the bore. Reuse one convex
    # sector for all contacts and specify the inertia of the whole ring once.
    alpha = math.pi / n
    points = [v for z in (-h, h) for x in (inner, outer * math.cos(alpha))
              for s in (-1, 1) for v in (x, s * x * math.tan(alpha), z)]
    et.SubElement(root.find("asset"), "mesh", name="sector_GC",
                  vertex=vec(points), inertia="convex")
    radial = outer * outer + inner * inner
    ix = mass * (radial / 4 + h * h / 3)
    et.SubElement(part, "inertial", pos="0 0 0", mass=str(mass),
                  diaginertia=vec([ix, ix, mass * radial / 2]))
    for j in range(n):
        t = alpha * (2 * j + 1) / 2
        et.SubElement(part, "geom", name=f"GC_{j:02}" if j else "GC", type="mesh",
                      mesh="sector_GC", quat=vec([math.cos(t), 0, 0, math.sin(t)]),
                      mass="0", **contact)


def assemble(root, spec):
    world = root.find("worldbody")
    # Add one hidden backlash hinge immediately behind each motor.
    joints = list(world.iter("joint"))
    if len(joints) != 6 or len(spec["play"]) != len(joints):
        raise ValueError("Expected five positioning joints and one gripper")
    for joint, width in zip(joints, spec["play"]):
        body = next(b for b in world.iter("body") if joint in b)
        extra = et.Element("joint", {
            "class": "backlash", "name": "play_" + joint.get("name"), "type": "hinge",
            "axis": joint.get("axis"), "range": vec([-width, width]), "solreflimit": ".002 1"
        })
        body.insert(list(body).index(joint) + 1, extra)

    if "mat" in spec:
        et.SubElement(world, "geom", name="mat", type="box", friction=".4 .01 .001",
                      rgba=".7 .7 .7 1", solref="-3000 -110", solimp="1 1 .001",
                      solmix="1000", **vectors(spec["mat"]))
        add_part(root, world, spec["part"])

    block = et.SubElement(world, "body", name="pickblock", **vectors(spec["block"]))
    et.SubElement(block, "freejoint", name="pickfree")
    et.SubElement(block, "geom", name="pickgeom", type="box", size=".007 .006 .006",
                  mass=".0025", friction=".45 .01 .001", rgba=".9 .5 .1 1")
    return root
