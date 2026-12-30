import argparse
import math
import os
import re
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

from arm_by_hand import JOINTS, TIP, URDF, HandArm

START_DEGREES = [0, -22, -75, -5, 0, 0]
CORNER_BALL_RADIUS = 0.0005


def arm_model(loose, grams=0, step=0.0005, contact_seconds=0.001, friction=0.4, feet="meshes"):
    text = open(URDF, encoding="utf-8").read()
    meshes = os.path.join(os.path.dirname(os.path.abspath(URDF)), "assets").replace("\\", "/")
    settings = f'<mujoco><compiler meshdir="{meshes}" strippath="true" fusestatic="false" discardvisual="true"/></mujoco>'
    spec = mujoco.MjSpec.from_string(re.sub(r"(<robot [^>]*>)", r"\1" + settings, text, count=1))
    spec.option.timestep = step
    spec.option.gravity = [0, 0, -9.81]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    hand = HandArm()
    contact = dict(solref=[contact_seconds, 1], solimp=[0.99, 0.999, 0.0001, 0.5, 2], friction=[friction, 0.0001, 0.00001])
    touches_only_floor = dict(contype=1, conaffinity=0)
    for geom in spec.geoms:
        geom.contype, geom.conaffinity = touches_only_floor["contype"], touches_only_floor["conaffinity"]
        geom.solref, geom.solimp, geom.friction = contact["solref"], contact["solimp"], contact["friction"]
    base = spec.body("base_link")
    if loose:
        base.pos = [0, 0, -hand.low]
        base.add_freejoint()
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], contype=0, conaffinity=1, **contact)
        if feet == "balls_at_corners":
            for geom in list(base.geoms):
                geom.contype = 0
            for x, y in hand.foot:
                base.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[CORNER_BALL_RADIUS, 0, 0],
                              pos=[x, y, hand.low + CORNER_BALL_RADIUS], mass=0, **touches_only_floor, **contact)
    if grams:
        side, kg = 0.02, grams / 1000
        spec.body(TIP).add_body(name="load").add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[side / 2] * 3, mass=kg, contype=0, conaffinity=0)
    for name in JOINTS:
        joint = spec.joint(name)
        joint.armature = 0.028
        joint.limited = mujoco.mjtLimited.mjLIMITED_FALSE
        act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=60, kv=4)
    model = spec.compile()
    assert abs(model.body_mass.sum() - hand.mass_and_centre(START_DEGREES, grams)[0]) < 1e-6, model.body_mass.sum()
    return model


def set_pose(model, data, degrees):
    for name, angle in zip(JOINTS, degrees):
        data.qpos[model.joint(name).qposadr[0]] = math.radians(angle)
        data.ctrl[model.actuator(name).id] = math.radians(angle)
    mujoco.mj_forward(model, data)


def lean_of(data, body):
    return math.degrees(math.acos(min(1.0, data.xmat[body].reshape(3, 3)[2, 2])))


def angle_where_it_tips(pan, way, grams, speed=1.0, **options):
    model = arm_model(True, grams, **options)
    data = mujoco.MjData(model)
    start = [pan] + START_DEGREES[1:]
    set_pose(model, data, start)
    base, lift = model.body("base_link").id, model.joint("shoulder_lift").qposadr[0]
    drive = model.actuator("shoulder_lift").id
    while data.time < 2:
        mujoco.mj_step(model, data)
    settled = lean_of(data, base)
    slid_from = data.xpos[base][:2].copy()
    while data.time < 2 + 110 / speed:
        data.ctrl[drive] = math.radians(START_DEGREES[1] + way * speed * (data.time - 2))
        mujoco.mj_step(model, data)
        if lean_of(data, base) > 0.1:
            return math.degrees(data.qpos[lift]), settled, float(np.linalg.norm(data.xpos[base][:2] - slid_from)) * 1000
    return None, settled, 0.0


def angle_by_hand(pan, way, grams):
    return HandArm().first_angle_that_tips(lambda a: [pan, a] + START_DEGREES[2:], START_DEGREES[1], START_DEGREES[1] + way * 110, grams)


def compare(case):
    pan, way, grams, options = case
    return case, angle_where_it_tips(pan, way, grams, **options), angle_by_hand(pan, way, grams)


def main():
    parser = argparse.ArgumentParser(description="When the SO-101 tips if it stands loose: in MuJoCo, straight from its URDF, beside the sum by hand.")
    parser.add_argument("--quick", action="store_true", help="only the main case")
    options = parser.parse_args()
    cases = [(pan, way, grams, {}) for pan in (0, 90, -35) for way in (1, -1) for grams in (0, 20, 50, 150)]
    if options.quick:
        cases = [(0, 1, 0, {})]
    else:
        cases_with_other_settings = [(0, 1, 0, settings) for settings in (
            {"speed": 0.25}, {"feet": "balls_at_corners"}, {"contact_seconds": 0.004}, {"step": 0.00025, "contact_seconds": 0.0005},
            {"friction": 1.0})]
        cases += cases_with_other_settings
        cases += [(pan, way, 0, {"feet": "balls_at_corners"}) for pan in (90, -35) for way in (1, -1)]
    print("pan  way      grams  MuJoCo  by hand  difference  leaned while settling  slid mm  settings")
    with ProcessPoolExecutor(12) as pool:
        for (pan, way, grams, settings), (angle, settled, slid), hand in pool.map(compare, cases):
            show = lambda x: "  none" if x is None else f"{x:6.2f}"
            off = "" if angle is None or hand is None else f"{angle - hand:+.2f}"
            print(f"{pan:4d} {'forward' if way > 0 else 'back':8s} {grams:4d}  {show(angle)}   {show(hand)}  {off:>9s}  {settled:.4f} {slid:16.2f}   {settings or ''}")


if __name__ == "__main__":
    main()
