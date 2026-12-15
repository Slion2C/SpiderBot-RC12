"""Generate the wheel-leg PROTO and capstone worlds without touching SpiderBot.proto."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "tools"))
from build_model import appearance, armor_geometry, box, camera_rotation, leg_model, physics, vec
from kinematics import LEGS


WHEEL_ORDER = ("FL", "FR", "RL", "RR")


def load_configs():
    cfg = json.loads((ROOT / "config.json").read_text(encoding="utf-8"))
    morph = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
    return cfg, morph


def _wheel(name, anchor, morph):
    x, y, z = anchor
    radius = morph["wheel_radius"]
    width = morph["wheel_width"]
    look = morph.get("look") or {}
    tire_c = look.get("rubber", ".12 .13 .14")
    hub_c = look.get("armor", ".75 .62 .22")
    ring_c = look.get("accent", ".28 .32 .36")
    cap_c = look.get("chassis", ".28 .32 .36")
    # Spokes lie in the wheel plane after the axle rotation; local Z is the axle.
    spokes = ''
    if look:
        spokes = ''.join(
            f'''Pose {{ rotation 0 0 1 {angle} children [
              Shape {{ appearance {appearance(look["steel"], 0.4, 0.5)} geometry Box {{ size {radius * 1.5} 0.0032 {width + 0.004} }} }} ] }}'''
            for angle in (0.0, 1.0471975512, 2.0943951024)
        )
    # Webots R2025a Cylinder symmetry axis is +Z; rotate 90 deg about +X so the
    # tire and collision cylinder align with the HingeJoint +Y axle (0 1 0).
    return f'''
    HingeJoint {{
      jointParameters HingeJointParameters {{ axis 0 1 0 anchor {x} {y} {z} dampingConstant 0.0002 }}
      device [
        RotationalMotor {{ name "wheel_{name}" maxTorque {morph["wheel_max_torque"]} maxVelocity {morph["wheel_max_speed"]}
          acceleration {morph["wheel_accel"]} controlPID 8 0 0 sound "" }}
        PositionSensor {{ name "wheel_{name}_sensor" }}
      ]
      endPoint Solid {{ translation {x} {y} {z} name "wheel_{name}_link" contactMaterial "wheel"
        children [
          Pose {{ rotation 1 0 0 1.57079632679 children [
            Shape {{ appearance {appearance(tire_c, 0.85, 0.05)} geometry Cylinder {{ radius {radius} height {width} subdivision 32 }} }}
            Shape {{ appearance {appearance(hub_c, 0.40, 0.35)} geometry Cylinder {{ radius {radius * 0.58} height {width + 0.003} subdivision 24 }} }}
            Shape {{ appearance {appearance(ring_c, 0.45, 0.3)} geometry Cylinder {{ radius {radius * 0.42} height {width + 0.005} subdivision 24 }} }}
            Shape {{ appearance {appearance(cap_c, 0.40, 0.5)} geometry Cylinder {{ radius {radius * 0.24} height {width + 0.007} subdivision 20 }} }}
            {spokes}
          ] }}
        ]
        boundingObject Pose {{ rotation 1 0 0 1.57079632679 children [
          Cylinder {{ radius {radius} height {width} }}
        ] }}
        physics {physics(0.04)}
      }}
    }}'''


def _mast(cfg, morph):
    hx, hy, hz = morph["mast_anchor"]
    lo, hi = morph["mast_limits"]
    # Depth range finders keep their calibrated 0.22 m height so elevation-map
    # coverage is unchanged; the visual is a flush sensor panel on the body top
    # (added in build_proto) instead of a tall mast boom.
    mast_h = float(cfg["depth_mast_height"])
    cam_z = mast_h - hz
    cam_x = -hx
    aux = float(cfg.get("aux_depth_offset", 0.12))
    aux_size = cfg.get("aux_depth_size", 96)
    return f'''
    HingeJoint {{
      jointParameters HingeJointParameters {{ axis 0 1 0 anchor {hx} {hy} {hz}
        minStop {lo} maxStop {hi} position 0 dampingConstant 0.02 }}
      device [
        RotationalMotor {{ name "mast_pitch" minPosition {lo} maxPosition {hi} maxTorque 2.0 maxVelocity 5.5
          controlPID 24 0 0.08 sound "" }}
        PositionSensor {{ name "mast_pitch_sensor" }}
      ]
      endPoint Solid {{ translation {hx} {hy} {hz} name "sensor_mast" contactMaterial "robot"
        children [
          RangeFinder {{ name "ground_depth" translation {cam_x} 0 {cam_z}
            rotation 0 1 0 1.57079632679 fieldOfView {cfg["depth_fov"]}
            width {cfg["depth_size"]} height {cfg["depth_size"]} minRange 0.03 maxRange 0.8 near 0.005 }}
          RangeFinder {{ name "ground_depth_front" translation {cam_x + aux} 0 {cam_z}
            rotation 0 1 0 1.57079632679 fieldOfView {cfg["depth_fov"]}
            width {aux_size} height {aux_size} minRange 0.03 maxRange 0.8 near 0.005 }}
          RangeFinder {{ name "ground_depth_rear" translation {cam_x - aux} 0 {cam_z}
            rotation 0 1 0 1.57079632679 fieldOfView {cfg["depth_fov"]}
            width {aux_size} height {aux_size} minRange 0.03 maxRange 0.8 near 0.005 }}
        ]
        # Only the short collar is a physical mast; the sensor bar has no collision.
        boundingObject Pose {{ translation 0.01 0 0.028 children [ Box {{ size 0.016 0.016 0.046 }} ] }}
        physics {physics(0.06)}
      }}
    }}'''


def _body_devices(cfg):
    sensors = []
    for name, angle in (("front", 0), ("front_left", 0.436332), ("front_right", -0.436332),
                        ("left", 1.570796), ("right", -1.570796)):
        sensors.append(
            f'''DistanceSensor {{ name "range_{name}" translation 0.127 0 0.058 rotation 0 0 1 {angle}
          type "generic" lookupTable [ 0 0 0, {cfg["sensor_max_range"]} {cfg["sensor_max_range"]} 0 ]
          numberOfRays 3 aperture 0.08 }}'''
        )
    return f'''
      Camera {{ name "recon_camera" translation 0.128 0 0.050 width {cfg["camera_size"][0]} height {cfg["camera_size"][1]}
        fieldOfView 1.15 near 0.005 far 10 antiAliasing TRUE }}
      LED {{ name "status_led" color [ 0.05 0.8 0.9, 1 0.5 0.05, 1 0.05 0.02 ]
        children [ {box([0.008, 0.05, 0.006], [0.115, 0, 0.018], ".05 .40 .50")} ] }}
      {"".join(sensors)}
    '''


def body_visuals(cfg, morph, body, axle):
    """Bit-style back plates: pale armour over a dark frame, amber markers and eyes."""
    look = morph.get("look")
    if not look:
        return f'''Pose {{ translation {vec(body["center"])} children [
        Shape {{ appearance {appearance(".14 .19 .19")} geometry {armor_geometry(*body["size"], 0.018)} }}
      ] }}
      Pose {{ translation -0.015 0 0.028 children [ Shape {{ appearance {appearance(".27 .34 .31")}
        geometry {armor_geometry(0.15, 0.10, 0.018, 0.014)} }} ] }}
      {box([0.035, 0.07, 0.03], [0.09, 0, 0.03], ".12 .16 .18")}
      {box([0.13, 0.06, 0.003], [-0.015, 0, 0.0385], ".05 .08 .10")}
      {box([0.012, 0.012, 0.002], [-0.060, 0, 0.041], ".06 .42 .50")}
      {box([0.012, 0.012, 0.002], [-0.015, 0, 0.041], ".06 .42 .50")}
      {box([0.012, 0.012, 0.002], [0.030, 0, 0.041], ".06 .42 .50")}
      {box(axle["size"], axle["center"], ".18 .20 .22")}
      {box([0.10, 0.008, 0.006], [-0.02, 0.047, 0.03], ".08 .55 .59")}
      {box([0.10, 0.008, 0.006], [-0.02, -0.047, 0.03], ".08 .55 .59")}'''
    armor, chassis, accent, glow = look["armor"], look["chassis"], look["accent"], look["glow"]
    dots = ''.join(box([0.010, 0.010, 0.0018], [x, 0, 0.0398], glow) for x in (0.018, 0.038, 0.058))
    eyes = ''.join(
        f'''Pose {{ translation 0.113 {sign * 0.031} 0.050 rotation 0 1 0 1.570796 children [
        Shape {{ appearance {appearance(glow, 0.35, 0.1)} geometry Cylinder {{ radius 0.0055 height 0.004 subdivision 16 }} }} ] }}'''
        for sign in (-1, 1)
    )
    return f'''
      Pose {{ translation {vec(body["center"])} children [ Shape {{ appearance {appearance(chassis, 0.35, 0.55)}
        geometry {armor_geometry(*body["size"], 0.018)} }} ] }}
      Pose {{ translation 0.032 0 0.030 children [ Shape {{ appearance {appearance(armor, 0.32, 0.42)} geometry {armor_geometry(0.076, 0.124, 0.018, 0.012)} }} ] }}
      Pose {{ translation -0.062 0 0.028 children [ Shape {{ appearance {appearance(armor, 0.32, 0.42)} geometry {armor_geometry(0.098, 0.114, 0.020, 0.013)} }} ] }}
      {box([0.028, 0.086, 0.030], [-0.003, 0, 0.018], chassis)}
      {dots}
      Pose {{ translation -0.058 0 0.041 children [ Shape {{ appearance {appearance(armor, 0.32, 0.42)} geometry {armor_geometry(0.070, 0.092, 0.012, 0.009)} }} ] }}
      {box([0.046, 0.062, 0.0016], [-0.058, 0, 0.0478], chassis)}
      {box([0.050, 0.004, 0.0016], [-0.058, 0.037, 0.0478], accent)}
      {box([0.050, 0.004, 0.0016], [-0.058, -0.037, 0.0478], accent)}
      {box([0.004, 0.080, 0.004], [-0.0935, 0, 0.045], accent)}
      {box([0.060, 0.004, 0.007], [-0.060, 0.058, 0.024], accent)}
      {box([0.060, 0.004, 0.007], [-0.060, -0.058, 0.024], accent)}
      {box([0.035, 0.07, 0.03], [0.09, 0, 0.03], chassis)}
      {box([0.030, 0.076, 0.012], [0.096, 0, 0.049], armor)}
      {box([0.002, 0.060, 0.005], [0.1115, 0, 0.050], chassis)}
      {eyes}
      {box(axle["size"], axle["center"], chassis)}
      {box([0.10, 0.008, 0.006], [-0.02, 0.047, 0.03], accent)}
      {box([0.10, 0.008, 0.006], [-0.02, -0.047, 0.03], accent)}'''


def build_proto(cfg, morph):
    body = morph["body_collision"]
    axle = morph["axle_bracket"]
    anchors = dict(zip(WHEEL_ORDER, morph["wheel_axis"]))
    leg_cfg = dict(cfg)
    leg_cfg.update(morph.get("gait_overrides") or {})
    if morph.get("foot"):
        leg_cfg["foot"] = morph["foot"]
    if morph.get("look"):
        leg_cfg["look"] = morph["look"]
    text = f'''#VRML_SIM R2025a utf8
# template language: javascript
# Generated by tools/build_morph_model.py. The RC12 SpiderBot.proto is not modified.
PROTO SpiderBotMorph [
  field SFVec3f translation 0 0 {cfg["stance_height"] + cfg["foot_radius"]}
  field SFRotation rotation 0 0 1 0
  field SFString name "SpiderBot"
  field SFString controller "spider_controller"
  field SFString customData "{{}}"
  field SFFloat massScale 1
  field SFFloat torqueLimit {cfg["max_torque"]}
] {{
  Robot {{ translation IS translation rotation IS rotation name IS name
    controller IS controller customData IS customData selfCollision TRUE
    children [
      {body_visuals(cfg, morph, body, axle)}
      {_body_devices(cfg)}
      InertialUnit {{ name "imu" }}
      Receiver {{ name "command_receiver" channel 1 }}
      Emitter {{ name "telemetry_emitter" channel 2 }}
      {_mast(cfg, morph)}
      {"".join(_wheel(name, anchors[name], morph) for name in WHEEL_ORDER)}
      {"".join(leg_model(leg, leg_cfg) for leg in LEGS)}
    ]
    boundingObject Group {{ children [
      Pose {{ translation {vec(body["center"])} children [ Box {{ size {vec(body["size"])} }} ] }}
      Pose {{ translation {vec(axle["center"])} children [ Box {{ size {vec(axle["size"])} }} ] }}
    ] }}
    physics {physics(cfg["body_mass"])}
  }}
}}
'''
    path = ROOT / "protos" / "SpiderBotMorph.proto"
    path.write_text(text, encoding="utf-8")
    return path


def _solid(name, translation, size, color, material="floor"):
    return f'''DEF {name} Solid {{ translation {vec(translation)} name "{name}" contactMaterial "{material}"
      children [ Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(size)} }} }} ]
      boundingObject Box {{ size {vec(size)} }} }}'''


def _paint(translation, size, color):
    return f'''Pose {{ translation {vec(translation)} children [
      Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(size)} }} }} ] }}'''


def _world(cfg, info, obstacles, paints, floor_center, floor_size, title, extra_robots=(), capture_net=False):
    data = json.dumps(json.dumps(info, ensure_ascii=True))
    eye = [floor_center[0] + 0.4, -2.4, 1.35]
    look = [floor_center[0], 0.0, 0.2]
    z = cfg["stance_height"] + cfg["foot_radius"]
    start = info.get("initial_translation", [0.0, 0.0, z])
    try:
        foot_cfg = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8")).get("foot") or {}
    except (OSError, ValueError):
        foot_cfg = {}
    foot_friction = foot_cfg.get("friction", 1.05)
    net = ""
    if capture_net:
        net = f'''DEF CAPTURE_NET Pose {{ translation 0 0 -2 children [ Shape {{
  appearance PBRAppearance {{ baseColor 0.95 0.62 0.18 transparency 0.35 roughness 0.35 metalness 0.2 }}
  geometry Box {{ size 0.34 0.34 0.46 }} }} ] }}
'''
    robots = "".join(extra_robots)
    text = f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/SpiderBotMorph.proto"
WorldInfo {{ title "{title}" basicTimeStep {cfg["time_step_ms"]}
  coordinateSystem "ENU" gravity 9.81 randomSeed 42
  contactProperties [
    ContactProperties {{ material1 "robot" material2 "floor" coulombFriction [ {cfg["friction"]} ]
      bounce 0 softCFM 0.00001 bumpSound "" rollSound "" slideSound "" }}
    ContactProperties {{ material1 "foot" material2 "floor" coulombFriction [ {foot_friction} ]
      bounce 0 softCFM 0.00001 bumpSound "" rollSound "" slideSound "" }}
    ContactProperties {{ material1 "wheel" material2 "floor" coulombFriction [ 0.65 0.18 ]
      bounce 0 softCFM 0.00001 bumpSound "" rollSound "" slideSound "" }}
    ContactProperties {{ material1 "robot" material2 "wheel" coulombFriction [ 0.05 ] bounce 0
      bumpSound "" rollSound "" slideSound "" }}
  ]
}}
Viewpoint {{ position {vec(eye)} orientation {vec(camera_rotation(eye, look))}
  near 0.005 follow "SpiderBot" }}
Background {{ skyColor [ 0.08 0.10 0.13 ] }}
DirectionalLight {{ direction -0.3 0.4 -1 intensity 1.8 castShadows TRUE }}
DirectionalLight {{ direction 0.5 -0.5 -1 intensity 0.7 }}
DEF FLOOR Solid {{ translation {floor_center[0]} {floor_center[1]} -0.01 name "floor" contactMaterial "floor"
  children [ Shape {{ appearance {appearance(".34 .37 .39")} geometry Box {{ size {floor_size[0]} {floor_size[1]} 0.02 }} }} ]
  boundingObject Box {{ size {floor_size[0]} {floor_size[1]} 0.02 }}
}}
{"".join(paints)}
{"".join(obstacles)}
{net}{robots}DEF SPIDER SpiderBotMorph {{ customData {data}
  translation {vec(start)}
  rotation {vec(info.get("initial_rotation", [0, 0, 1, 0]))}
  massScale {info.get("mass_scale", cfg["mass_scale"])}
  torqueLimit {info.get("max_torque", cfg["max_torque"])}
}}
Robot {{ name "test_supervisor" supervisor TRUE controller "test_supervisor" customData {data}
  children [ Emitter {{ name "command_emitter" channel 1 }}
    Receiver {{ name "telemetry_receiver" channel 2 }} ]
}}
'''
    return text


def arena_geometry():
    obstacles = []
    paints = []
    paints.append(_paint([1.2, 0, 0.002], [2.4, 1.6, 0.001], ".28 .36 .40"))
    paints.append(_paint([2.325, 0, 0.002], [0.65, 1.4, 0.001], ".42 .28 .12"))
    paints.append(_paint([4.3, 0, 0.002], [1.8, 1.6, 0.001], ".30 .33 .28"))
    paints.append(_paint([5.9, 0, 0.002], [1.4, 1.6, 0.001], ".38 .22 .22"))
    # 175 mm arch over x=2.00..2.65. The crawl finishes at odometry 2.85
    # (world x~3.00..3.10), and the rear feet trail the body by ~0.13 m. A
    # 0.80 m lintel (to x=2.80) left the rear leg under the slab when the
    # robot unfolded; the 0.65 m lintel clears it for both the headless and
    # the interactive run (whose odometry differs by ~0.1 m). The first step
    # face stays at x=3.54.
    obstacles.append(_solid("ARCH_L", [2.325, 0.46, 0.20], [0.65, 0.12, 0.40], ".45 .32 .18"))
    obstacles.append(_solid("ARCH_R", [2.325, -0.46, 0.20], [0.65, 0.12, 0.40], ".45 .32 .18"))
    obstacles.append(_solid("ARCH_TOP", [2.325, 0.0, 0.205], [0.65, 1.04, 0.06], ".55 .36 .16"))
    paints.append(_paint([2.00, 0.0, 0.18], [0.01, 0.7, 0.08], ".95 .45 .05"))
    # DEF TERRAIN_* is walkable ground in the supervisor, matching the RC12
    # terrain worlds. A STEP_* solid is an elevated contact and is reported
    # as a self-collision, so the climb never counts as support.
    for index, (x, height, length) in enumerate(((3.75, 0.025, 0.42), (4.25, 0.030, 0.48), (4.85, 0.028, 0.62))):
        obstacles.append(_solid(f"TERRAIN_{index}", [x, 0.0, height / 2], [length, 1.3, height], ".40 .43 .38"))
    obstacles.append(f'''DEF BEACON Solid {{ translation 6.15 0.0 0.18 name "beacon" contactMaterial "floor"
      children [ Shape {{ appearance PBRAppearance {{ baseColor 0.9 0.02 0.02 emissiveColor 0.55 0.0 0.0 roughness 0.35 }}
        geometry Box {{ size 0.05 0.22 0.36 }} }} ]
      boundingObject Box {{ size 0.05 0.22 0.36 }} }}''')
    return obstacles, paints


def hunt_arena_geometry():
    obstacles = []
    paints = []
    paints.append(_paint([1.2, 0.0, 0.002], [2.4, 1.6, 0.001], ".28 .36 .40"))
    paints.append(_paint([2.8, 1.6, 0.002], [2.0, 1.0, 0.001], ".30 .34 .30"))
    red = "PBRAppearance { baseColor 0.90 0.04 0.03 emissiveColor 0.55 0.02 0.01 roughness 0.4 metalness 0.1 }"
    obstacles.append(f'''DEF TARGET Solid {{ translation 2.6 0.0 0.23 name "target" contactMaterial "floor"
      children [ Shape {{ appearance {red} geometry Box {{ size 0.18 0.18 0.38 }} }}
        Pose {{ translation 0 0 0.24 children [ Shape {{ appearance {red} geometry Sphere {{ radius 0.05 }} }} ] }} ]
      boundingObject Pose {{ translation 0 0 0 children [ Box {{ size 0.18 0.18 0.38 }} ] }} }}''')
    return obstacles, paints


def guard_robot(name, x, y, z, result_dir, cfg):
    """Second spider of the nest: scripted roll-out then sentry scan, no UDP, no telemetry."""
    info = {"scenario": "swarm_guard", "morph": True, "link": False, "no_emitter": True,
            "initial_translation": [x, y, z], "result_dir": str(result_dir),
            "morph_script": [{"t": 1.0, "mode": "WHEEL_ROVER", "vx": 0.30, "wz": 0.0},
                             {"t": 3.0, "vx": 0.0, "wz": 0.0},
                             {"t": 3.6, "mode": "SENTRY_GIMBAL", "vx": 0.0, "wz": 0.0}]}
    data = json.dumps(json.dumps(info, ensure_ascii=True))
    robot_name = "Guard" + name[5:]
    return f'''DEF {name} SpiderBotMorph {{ name "{robot_name}" customData {data}
  translation {vec([x, y, z])}
  massScale {cfg["mass_scale"]}
  torqueLimit {cfg["max_torque"]}
}}
'''


def write_worlds(cfg, runs=None):
    z = cfg["stance_height"] + cfg["foot_radius"]
    arena_info = {"scenario": "interactive", "morph": True, "uneven": True, "initial_translation": [0.35, 0.0, z]}
    sandbox_info = {"scenario": "interactive", "morph": True, "initial_translation": [0.0, 0.0, z]}
    hunt_info = {"scenario": "interactive", "morph": True, "initial_translation": [0.35, 0.0, z],
                 "target": {"path": [[2.6, 0.0], [3.2, 0.0], [3.6, 0.35], [4.0, 0.60], [4.4, 0.35], [4.8, 0.0], [5.2, -0.35], [5.6, -0.60], [6.0, -0.35], [6.4, 0.0]], "speed": 0.9}}
    nest_info = dict(hunt_info)
    if runs:
        arena_info.update(runs.get("arena", {}))
        sandbox_info.update(runs.get("sandbox", {}))
        hunt_info.update(runs.get("hunt", {}))
        nest_info.update(runs.get("hunt", {}))
    obstacles, paints = arena_geometry()
    arena = _world(cfg, arena_info, obstacles, paints, (3.3, 0.0), (9.0, 4.6), "SpiderBot Morph Capstone Arena",
                   capture_net=True)
    sandbox = _world(cfg, sandbox_info, [], [], (0.0, 0.0), (8.0, 8.0), "SpiderBot Morph Sandbox")
    hunt_obstacles, hunt_paints = hunt_arena_geometry()
    hunt = _world(cfg, hunt_info, hunt_obstacles, hunt_paints, (2.5, 0.0), (11.0, 7.0), "SpiderBot Hunt Arena",
                  capture_net=True)
    guards = [guard_robot("GUARD", 0.35, 1.4, z, ROOT / "results" / "nest-guard-1", cfg),
              guard_robot("GUARD2", 0.35, -1.4, z, ROOT / "results" / "nest-guard-2", cfg)]
    nest = _world(cfg, nest_info, hunt_obstacles, hunt_paints, (2.5, 0.0), (11.0, 7.0), "SpiderBot Nest Arena",
                  extra_robots=guards, capture_net=True)
    arena_path = ROOT / "worlds" / "capstone_morph_arena.wbt"
    sandbox_path = ROOT / "worlds" / "morph_sandbox.wbt"
    hunt_path = ROOT / "worlds" / "hunt_arena.wbt"
    nest_path = ROOT / "worlds" / "nest_arena.wbt"
    arena_path.write_text(arena, encoding="utf-8")
    sandbox_path.write_text(sandbox, encoding="utf-8")
    hunt_path.write_text(hunt, encoding="utf-8")
    nest_path.write_text(nest, encoding="utf-8")
    return arena_path, sandbox_path, hunt_path, nest_path


def generate():
    cfg, morph = load_configs()
    proto = build_proto(cfg, morph)
    worlds = write_worlds(cfg)
    return proto, worlds


if __name__ == "__main__":
    proto, worlds = generate()
    print(f"Wrote {proto}")
    for path in worlds:
        print(f"Wrote {path}")









