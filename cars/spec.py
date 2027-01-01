"""Portable geometry contract. No USD, GPU, or solver process needed.

Coordinates are absolute within /Car unless named otherwise. The C++ builders
use the front axle's ground point, so translate +wheelbase exactly once here.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
IDS = ("W09_44", "MCL33_14", "VJM11_31", "RS18_27")
ORDER = ("FL", "FR", "RL", "RR")
BASE = 3.725
OFF = (1.70, 0.0, 0.290)
HUB_Z = (0.327410, 0.326835)
DRS = (-0.4871, 0.0, 0.876)
JACK = (-0.301, 0.0, 0.8405)
EYE = (-0.3945, 0.0, 0.8305)
COLUMN = (2.670, 0.0, 0.697)
COLUMN_AXIS = (-math.cos(math.radians(5)), 0.0, -math.sin(math.radians(5)))
FLAP_OPEN_RAD = -0.385
DRY = {"Soft": ("yellow", [0.62, 0.56, 0.042]),
       "Supersoft": ("red", [0.58, 0.0185, 0.0128])}
GREEN = [0.035, 0.57, 0.066]
NAME = ("UpperForward", "UpperAft", "LowerForward", "LowerAft")


def _array(text):
    return [float(s.strip().removesuffix("f")) for s in text.split(",")]


def _pickups():
    """Use the same physical joints as the meshes, not fitted bounding boxes."""
    code = (PROJECT / "apex" / "wheels.cpp").read_text(encoding="utf-8")
    pattern = re.compile(r'\{"([^"]+)",\s*\{([^}]+)\},\s*\{([^}]+)\},\s*(true|false),')
    rows = []
    for axle in ("FRONT", "REAR"):
        section = code.split(f"const Link {axle}_LINKS[] = ", 1)[1].split("};", 1)[0]
        links = [(key, _array(inboard), _array(outboard), track == "true")
                 for key, inboard, outboard, track in pattern.findall(section)]
        if len(links) != 6:
            raise RuntimeError(f"Unexpected {axle} pickup table in apex/wheels.cpp")
        rows.append(links)
    return rows


def _unit(v):
    length = math.hypot(*v)
    return [value / length for value in v]


def _wheel(corner, table):
    rear = int(corner[0] == "R")
    side = 1 if corner[1] == "L" else -1
    hub_z = HUB_Z[rear]
    shift = hub_z - 0.335
    center = [0.0 if rear else BASE, side * (0.772 if rear else 0.814), hub_z]
    location = "Corners/" + corner
    axle = location + "/Upright/Axle"
    parts = NAME + (("Pullrod", "ToeLink") if rear else ("Pushrod", "TrackRod"))

    def point(row, lift=0.0):
        return [round(row[0] + BASE, 7), round(side * row[1], 7), round(row[2] + lift, 7)]

    def segment(name, a, b, folder="Links"):
        p, q = point(a), point(b, shift)
        return dict(name=name, path=f"{location}/{folder}/{name}", in_m=p, out_m=q,
                    length_m=round(math.dist(p, q), 10))

    links = []
    for index, (label, a, b, steers) in enumerate(table[rear]):
        row = segment(parts[index], a, b)
        row["apex_label"] = label
        row["inboard_joint"] = ("rocker" if index == 4 else
                                "rack" if steers else "fixed_ball")
        links.append(row)
    services = []
    if rear:
        services.append(segment("Halfshaft", [-3.660, .090, .320],
                                [-3.725, .6038, .330], "Services"))
    for k, name in enumerate(("BrakeLine", "SensorLoom")):
        a = [-3.560 - .012*k, .120, .455] if rear else [-.200 - .012*k, .120, .512]
        b = [-3.760, .5588, .440] if rear else [-.026 - .010*k, .6055, .455]
        services.append(segment(name, a, b, "Services"))
    lo, hi = links[2]["out_m"], links[0]["out_m"]
    return dict(
        path=location, center_m=center, contact_m=center[:2] + [0.0],
        loaded_radius_m=hub_z, unloaded_diameter_m=.670,
        tread_width_m=.405 if rear else .305, section_width_m=.456 if rear else .372,
        rim_diameter_m=.3302, size="405/670-13" if rear else "305/670-13",
        camber_x_deg=side * (1.8 if rear else 3.4), steered=not rear,
        steering_axis={"point_m": lo, "unit": _unit([a-b for a, b in zip(hi, lo)])},
        spin_axis_local=[0, 1, 0], upright=location + "/Upright", axle=axle,
        caliper=axle + "/Caliper", duct=axle + "/BrakeDuct",
        spin=axle + "/Spin", tire=axle + "/Spin/Tire", rim=axle + "/Spin/Rim",
        disc=axle + "/Spin/BrakeDisc", hub=axle + "/Spin/Hub",
        wheel_query=axle + "/WheelQuery", links=links, services=services,
    )


def specification(asset_id, table=None):
    if asset_id not in IDS:
        raise ValueError(asset_id)
    if table is None:
        table = _pickups()
    source = json.loads((HERE / asset_id / "source.json").read_text(encoding="utf-8"))
    name = source["dry"]
    label, ink = DRY[name]
    assert int(asset_id.split("_")[1]) == source["entry"]
    return dict(
        number=source["entry"], chassis=source["chassis"], constructor=source["constructor"],
        usd=f"{asset_id}/car.usd", default_prim="/Car",
        source=f"{asset_id}/source.json", source_root="../apex", rig_api="rig.py",
        historical_notes="SOURCES.md", builder="build.sh",
        path_convention="file paths relative to cars/manifest.json; prim paths relative to the referenced /Car",
        units="meters", meters_per_unit=1, time_unit="seconds",
        axes={"forward": "+X", "left": "+Y", "up": "+Z", "handedness": "right"},
        origin="ground below rear axle midpoint at nominal ride height",
        body_offset_m=list(OFF), body_offset_direction="asset origin to physics body frame, expressed in asset axes",
        wheelbase_m=BASE, track_m={"front": 1.628, "rear": 1.544},
        floor_rake_deg=round(math.degrees(math.atan(.012)), 6),
        overhang_m={"front": 1.1864, "rear": .7045},
        chassis_proxy="Proxies/Chassis", wheel_order=list(ORDER),
        wheels={corner: _wheel(corner, table) for corner in ORDER},
        tires={"variant_set": "tires", "default": "dry",
               "dry": {"compound": name, "marking": label, "ink_linear_rgb": ink,
                       "unloaded_diameter_m": .670, "sizes": ["305/670-13","405/670-13"]},
               "wet": {"compound": "Intermediate", "marking": "green", "ink_linear_rgb": GREEN,
                       "unloaded_diameter_m": .675, "sizes": ["305/675-13","405/675-13"],
                       "loaded_radius": "same cambered support envelope as dry, see wheels[*].loaded_radius_m",
                       "model": "directional chevron with circumferential channels", "groove_depth_m": .0043}},
        cockpit={"path": "Cockpit/Steering", "pivot_m": list(COLUMN), "axis": list(COLUMN_AXIS),
                 "insert": "generic helmeted insert, opaque metallic visor"},
        drs={"path": "Aero/Rear/Flap", "hinge_m": list(DRS), "axis": [0, 1, 0],
             "range_rad": [0, FLAP_OPEN_RAD], "actuator": "Aero/Rear/Actuator"},
        limits={"front_steer_rad": [-.42, .42], "compression_m": [-.045, .045],
                "cockpit_rad": [-3.49, 3.49], "spin_rad": "continuous, unwrapped",
                "drs_fraction": [0, 1]},
        estimated=["common wheelbase, tracks, overhangs and floor slope",
                   "body-frame offset, pickup coordinates, steering axes and control limits",
                   "inflated sections, rounded loaded envelopes and intermediate tread pattern",
                   "unseen surfaces, wing slots, underfloor details and small artwork"],
        visual_features=source["visual_features"],
        studio=f"{asset_id}/studio.usda", studio_wet=f"{asset_id}/studio_wet.usda",
        studio_gray=f"{asset_id}/studio_gray.usda",
    )


def make_manifest():
    table = _pickups()
    return {asset_id: specification(asset_id, table) for asset_id in IDS}


def read_manifest():
    return json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))


if __name__ == "__main__":
    index = make_manifest()
    (HERE / "manifest.json").write_text(json.dumps(index, indent=2) + "\n", encoding="utf-8")
    print("Car definitions, not an export check:", ", ".join(index))
