"""Generate self-contained local PROTO and worlds from config.json."""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
from kinematics import LEGS, BASE_YAW, hip, neutral, body_to_leg, inverse
from course import terrain_blocks


def load_config():
    return json.loads((ROOT / "config.json").read_text(encoding="utf-8"))


def vec(values):
    return " ".join(f"{x:.10g}" for x in values)


def appearance(color):
    return f"PBRAppearance {{ baseColor {color} roughness 0.7 metalness 0.2 }}"


def box(size,translation,color,rotation="0 0 1 0"):
    return f'''Pose {{ translation {vec(translation)} rotation {rotation} children [
      Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(size)} }} }} ] }}'''


def joint_housing():
    return f'''Shape {{ appearance {appearance('.16 .19 .21')} geometry Sphere {{ radius .018 subdivision 2 }} }}
      Pose {{ translation 0 -.018 0 rotation 1 0 0 1.570796 children [
        Shape {{ appearance {appearance('.55 .58 .58')} geometry Cylinder {{ radius .010 height .004 subdivision 12 }} }} ] }}'''


def armor_geometry(x,y,z,chamfer):
    ring=[(-x/2+chamfer,-y/2),(x/2-chamfer,-y/2),(x/2,-y/2+chamfer),(x/2,y/2-chamfer),
          (x/2-chamfer,y/2),(-x/2+chamfer,y/2),(-x/2,y/2-chamfer),(-x/2,-y/2+chamfer)]
    vertices=[(a,b,h) for h in (-z/2,z/2) for a,b in ring]
    faces=[list(reversed(range(8))),list(range(8,16))]
    faces += [[i,(i+1)%8,(i+1)%8+8,i+8] for i in range(8)]
    return 'IndexedFaceSet { coord Coordinate { point [ '+', '.join(vec(p) for p in vertices)+' ] } coordIndex [ '+', '.join(' '.join(str(i) for i in face)+' -1' for face in faces)+' ] }'


def recon_devices(cfg):
    sensors=[]
    auxiliary=[]
    for label,sign in (('front',1),('rear',-1)):
        x=sign*cfg.get('aux_depth_offset',.12)
        auxiliary.append(f'''RangeFinder {{ name "ground_depth_{label}" translation {x} 0 {cfg['depth_mast_height']}
          rotation 0 1 0 1.57079632679 fieldOfView {cfg['depth_fov']}
          width {cfg.get('aux_depth_size',96)} height {cfg.get('aux_depth_size',96)} minRange .03 maxRange .8 near .005 }}''')
    for name,angle in [('front',0),('front_left',.436332),('front_right',-.436332),('left',1.570796),('right',-1.570796)]:
        sensors.append(f'''DistanceSensor {{ name "range_{name}" translation .127 0 .058 rotation 0 0 1 {angle}
          type "generic" lookupTable [ 0 0 0, {cfg['sensor_max_range']} {cfg['sensor_max_range']} 0 ]
          numberOfRays 3 aperture .08 }}''')
    return f'''
      RangeFinder {{ name "ground_depth" translation 0 0 {cfg['depth_mast_height']}
        rotation 0 1 0 1.57079632679 fieldOfView {cfg['depth_fov']}
        width {cfg['depth_size']} height {cfg['depth_size']} minRange .03 maxRange .8 near .005 }}
      {''.join(auxiliary)}
      {box([.26,.008,.008],[0,0,cfg['depth_mast_height']+.024],'.18 .24 .25')}
      {box([.022,.025,.016],[cfg.get('aux_depth_offset',.12),0,cfg['depth_mast_height']+.014],'.22 .3 .32')}
      {box([.022,.025,.016],[-cfg.get('aux_depth_offset',.12),0,cfg['depth_mast_height']+.014],'.22 .3 .32')}
      {box([.012,.012,cfg['depth_mast_height']-.05],[-.03,0,(cfg['depth_mast_height']+.05)/2],'.15 .2 .22')}
      {box([.05,.04,.016],[0,0,cfg['depth_mast_height']+.014],'.22 .3 .32')}
      Camera {{ name "recon_camera" translation .128 0 .050 width {cfg['camera_size'][0]} height {cfg['camera_size'][1]}
        fieldOfView 1.15 near .005 far 10 antiAliasing TRUE }}
      LED {{ name "status_led" color [ .05 .8 .9, 1 .5 .05, 1 .05 .02 ]
        children [ {box([.008,.05,.006],[.115,0,.018],'.05 .4 .5')} ] }}
      {''.join(sensors)}
    '''


def segment(length, width, color):
    return f'''Pose {{ translation {length / 2} 0 0 children [
      Shape {{ appearance {appearance(color)} geometry Box {{ size {length} {width} {width} }} }}
    ] }}'''


def physics(mass):
    return f"Physics {{ density -1 mass %<= fields.massScale.value * {mass} >% }}"


def motor(leg, joint, cfg, i):
    lo, hi = (math.radians(v) for v in cfg["joint_limits_deg"][i])
    return f'''device [
      RotationalMotor {{ name "{leg}_{joint}" minPosition {lo} maxPosition {hi}
        maxTorque IS torqueLimit maxVelocity {cfg['max_velocity']}
        controlPID {vec(cfg['motor_pid'])} acceleration {cfg.get('motor_acceleration',12)} sound "" }}
      PositionSensor {{ name "{leg}_{joint}_sensor" }}
    ]'''


def leg_model(leg, cfg):
    a, b, c = cfg["lengths"]
    hx, hy = hip(leg, cfg)
    q = inverse(body_to_leg(neutral(leg, cfg), leg, cfg), cfg)
    limits = [[math.radians(v) for v in pair] for pair in cfg["joint_limits_deg"]]
    pad=cfg['foot_pad_size']
    rod=c-cfg.get('tibia_tip_clearance',.02)
    carriage=cfg.get('ankle_carriage_mass',.003)
    return f'''
    Pose {{ translation {hx} {hy} 0 rotation 0 0 1 {BASE_YAW[leg]} children [
      HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 0 1 position 0
        minStop {limits[0][0]} maxStop {limits[0][1]} dampingConstant 0.001 }}
        {motor(leg, 'hip_yaw', cfg, 0)}
        endPoint DEF {leg}_COXA Solid {{ name "{leg}_coxa" contactMaterial "robot"
          children [ {segment(a, .028, '.20 .24 .27')} {joint_housing()}
            HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {a} 0 0
              position {q[1]} minStop {limits[1][0]} maxStop {limits[1][1]} dampingConstant 0.001 }}
              {motor(leg, 'hip_pitch', cfg, 1)}
              endPoint DEF {leg}_FEMUR Solid {{ translation {a} 0 0 rotation 0 1 0 {q[1]}
                name "{leg}_femur" contactMaterial "robot"
                children [ {segment(b, .028, '.39 .43 .43')} {joint_housing()}
                  {box([b*.65,.032,.006],[b*.48,0,.018],'.23 .31 .29')}
                  HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {b} 0 0
                    position {q[2]} minStop {limits[2][0]} maxStop {limits[2][1]} dampingConstant 0.001 }}
                    {motor(leg, 'knee_pitch', cfg, 2)}
                    endPoint DEF {leg}_TIBIA TouchSensor {{ translation {b} 0 0 rotation 0 1 0 {q[2]}
                      name "{leg}_tibia_contact" type "bumper" contactMaterial "robot"
                      children [ {segment(rod, .024, '.16 .20 .22')} {joint_housing()}
                        {box([c-rod,.008,.008],[(c+rod)/2,0,0],'.48 .53 .55')}
                        {box([c*.65,.006,.005],[c*.5,-.014,0],'.38 .52 .50')}
                        SliderJoint {{ jointParameters JointParameters {{ axis 1 0 0
                            minStop {cfg['suspension_limits'][0]} maxStop {cfg['suspension_limits'][1]}
                            springConstant {cfg['suspension_spring']} dampingConstant {cfg['suspension_damping']} }}
                          device [ PositionSensor {{ name "{leg}_suspension_sensor" }} ]
                          endPoint Solid {{ translation {c} 0 0 name "{leg}_ankle_carriage"
                            children [ Shape {{ appearance {appearance('.45 .5 .51')} geometry Sphere {{ radius .004 subdivision 2 }} }}
                        Hinge2Joint {{ jointParameters HingeJointParameters {{ axis 0 1 0
                            position {-q[1]-q[2]} minStop -2.9 maxStop 1.3 dampingConstant .003
                            }}
                          jointParameters2 JointParameters {{ axis 1 0 0 minStop -.4 maxStop .4 springConstant .12 dampingConstant .008 }}
                          device [ RotationalMotor {{ name "{leg}_ankle_pitch" minPosition -2.9 maxPosition 1.3
                            maxTorque {cfg['ankle_max_torque']} maxVelocity 6 controlPID 15 0 0 sound "" }}
                            PositionSensor {{ name "{leg}_ankle_pitch_sensor" }} ]
                          device2 [ PositionSensor {{ name "{leg}_ankle_roll_sensor" }} ]
                          endPoint Solid {{ rotation 0 1 0 {-q[1]-q[2]} name "{leg}_ankle_shell" children [
                              Shape {{ appearance {appearance('.4 .47 .48')} geometry Sphere {{ radius {cfg.get("ankle_shell_radius",.009)} subdivision 2 }} }}
                            DEF {leg}_FOOT TouchSensor {{
                            name "{leg}_foot_contact" type "force-3d" lookupTable [] contactMaterial "robot" children [
                              {box([.028,.025,.006],[0,0,-.003],'.25 .3 .32')}
                              {box([.038,.030,.006],[0,0,-.009],'.08 .1 .11')}
                              {''.join(box([.015,.005,.004],[.016,y,-.008],'.48 .53 .5') for y in (-.011,0,.011))}
                              {box([.006,.026,.004],[-.016,0,-.009],'.12 .16 .17')}
                            ] boundingObject Pose {{ translation 0 0 {-pad[2]/2} children [ Box {{ size {vec(pad)} }} ] }}
                            physics {physics(cfg['foot_mass']-.002)} }}
                          ] boundingObject Sphere {{ radius {cfg.get("ankle_shell_radius",.009)} }} physics {physics(.002)} }}
                        }}
                            ] boundingObject Sphere {{ radius .004 }} physics {physics(carriage)}
                          }}
                        }}
                      ]
                      boundingObject Group {{ children [
                        Pose {{ translation {rod / 2} 0 0 children [ Box {{ size {rod} .024 .024 }} ] }}
                        Pose {{ translation {(c+rod)/2} 0 0 children [ Box {{ size {c-rod} .008 .008 }} ] }}
                      ] }}
                      physics {physics(cfg['link_masses'][2]-cfg['foot_mass']-carriage)}
                    }}
                  }}
                ]
                boundingObject Pose {{ translation {b / 2} 0 0 children [ Box {{ size {b} .028 .028 }} ] }}
                physics {physics(cfg['link_masses'][1])}
              }}
            }}
          ]
          boundingObject Pose {{ translation {a / 2} 0 0 children [ Box {{ size {a} .028 .028 }} ] }}
          physics {physics(cfg['link_masses'][0])}
        }}
      }}
    ] }}'''


def build_proto(cfg):
    text = f'''#VRML_SIM R2025a utf8
# template language: javascript
# Generated by tools/build_model.py; edit config.json and regenerate.
PROTO SpiderBot [
  field SFVec3f translation 0 0 {cfg['stance_height'] + cfg['foot_radius']}
  field SFRotation rotation 0 0 1 0
  field SFString controller "spider_controller"
  field SFString customData "{{}}"
  field SFFloat massScale 1
  field SFFloat torqueLimit {cfg['max_torque']}
] {{
  Robot {{ translation IS translation rotation IS rotation name "SpiderBot"
    controller IS controller customData IS customData selfCollision TRUE
    children [
      Shape {{ appearance {appearance('.14 .19 .19')} geometry {armor_geometry(*cfg['body_size'],.02)} }}
      Pose {{ translation -.015 0 .033 children [ Shape {{ appearance {appearance('.27 .34 .31')}
        geometry {armor_geometry(.16,.11,.025,.018)} }} ] }}
      {box([.035,.075,.043],[.099,0,.04],'.12 .16 .18')}
      Pose {{ translation .120 0 .05 rotation 0 1 0 1.570796 children [
        Shape {{ appearance {appearance('.04 .07 .09')} geometry Cylinder {{ radius .018 height .012 subdivision 24 }} }}
      ] }}
      {box([.10,.008,.008],[-.02,.047,.049],'.08 .55 .59')}
      {box([.10,.008,.008],[-.02,-.047,.049],'.08 .55 .59')}
      {''.join(box([.004,.055,.003],[-.068+i*.01,0,.048],'.08 .10 .11') for i in range(8))}
      {box([.007,.007,.08],[-.09,.045,.065],'.11 .14 .15')}
      {recon_devices(cfg)}
      InertialUnit {{ name "imu" }}
      Receiver {{ name "command_receiver" channel 1 }}
      Emitter {{ name "telemetry_emitter" channel 2 }}
      {''.join(leg_model(leg, cfg) for leg in LEGS)}
    ]
    boundingObject Group {{ children [ Box {{ size {vec(cfg['body_size'])} }}
      Pose {{ translation -.015 0 .033 children [ Box {{ size .16 .11 .025 }} ] }}
      Pose {{ translation .099 0 .04 children [ Box {{ size .05 .075 .043 }} ] }}
    ] }}
    physics {physics(cfg['body_mass'])}
  }}
}}
'''
    (ROOT / "protos" / "SpiderBot.proto").write_text(text, encoding="utf-8")


def camera_rotation(eye, target):
    def norm(v):
        n = math.sqrt(sum(x*x for x in v))
        return [x/n for x in v]
    def cross(a,b):
        return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
    f = norm([t-e for t,e in zip(target,eye)])
    r = norm(cross(f, [0,0,1]))
    u = cross(r,f)
    # Webots ENU viewpoint looks along local +X with local +Z up.
    m = [[f[i],-r[i],u[i]] for i in range(3)]
    angle = math.acos(max(-1,min(1,(sum(m[i][i] for i in range(3))-1)/2)))
    axis = norm([m[2][1]-m[1][2],m[0][2]-m[2][0],m[1][0]-m[0][1]])
    return axis+[angle]


def write_world(path, cfg, run=None):
    info = run or {"scenario": "interactive"}
    data = json.dumps(json.dumps(info, ensure_ascii=True))
    eye = [.85,-1.05,.75]
    obstacles=[]
    terrain_kind=info.get('terrain_kind',info.get('scenario',''))
    floor_top=-.15 if terrain_kind in ('terrain_deep_gap','terrain_course') else 0.
    floor_size=12 if info.get('scenario')=='endurance' or terrain_kind=='terrain_course' else 6
    for i,(x,y,top,sx,sy) in enumerate(terrain_blocks(terrain_kind)):
        thickness=top-floor_top
        obstacles.append(f'''DEF TERRAIN_{i} Solid {{ translation {x} {y} {(top+floor_top)/2} name "terrain_{i}" contactMaterial "floor"
          children [ Shape {{ appearance {appearance('.36 .43 .38')} geometry Box {{ size {sx} {sy} {thickness} }} }} ]
          boundingObject Box {{ size {sx} {sy} {thickness} }} }}''')
    if terrain_kind.startswith('terrain_slope_'):
        up='up' in terrain_kind
        degree=int(terrain_kind.rsplit('_',1)[-1])
        angle=math.radians(degree)*(1 if up else -1)
        rise=math.sin(abs(angle))
        center_z=rise/2-.01*math.cos(angle)
        obstacles.append(f'''DEF TERRAIN_0 Solid {{ translation .8 0 {center_z} rotation 0 1 0 {-angle}
          name "slope" contactMaterial "floor" children [ Shape {{ appearance {appearance('.36 .43 .38')}
          geometry Box {{ size 1 1.2 .02 }} }} ] boundingObject Box {{ size 1 1.2 .02 }} }}''')
        if not up:
            obstacles.append(f'''DEF TERRAIN_1 Solid {{ translation -.4 0 {rise/2} name "approach" contactMaterial "floor"
              children [ Shape {{ appearance {appearance('.36 .43 .38')} geometry Box {{ size 1.4 1.2 {rise} }} }} ]
              boundingObject Box {{ size 1.4 1.2 {rise} }} }}''')
        else:
            obstacles.append(f'''DEF TERRAIN_1 Solid {{ translation 2.1 0 {rise/2} name "exit" contactMaterial "floor"
              children [ Shape {{ appearance {appearance('.36 .43 .38')} geometry Box {{ size 1.6 1.2 {rise} }} }} ]
              boundingObject Box {{ size 1.6 1.2 {rise} }} }}''')
    if info.get('scenario') in ('auto_nav','sensors') or info.get('recon_arena') or terrain_kind=='terrain_course':
        definitions=[(.98,0,.24,.8,.34),(-.9,.7,.3,.4,.28),(.7,1.3,.5,.25,.32),
                     (1.7,-.9,.3,.65,.3),(-1.4,-1.2,.45,.4,.25)]
        if info.get('scenario')=='sensors':definitions=definitions[:1]
        if terrain_kind=='terrain_course':definitions=[(2.70,0,.12,.16,.22)]
        for i,(x,y,sx,sy,sz) in enumerate(definitions):
            obstacles.append(f'''DEF OBSTACLE_{i} Solid {{ translation {x} {y} {sz/2}
              name "obstacle_{i}" contactMaterial "floor"
              children [ Shape {{ appearance {appearance('.64 .35 .16')} geometry Box {{ size {sx} {sy} {sz} }} }}
                {box([sx+.002,.035,.035],[0,-sy/2-.001,sz*.2],'.9 .66 .23')}
              ] boundingObject Box {{ size {sx} {sy} {sz} }} }}''')
    grid=''.join(box([6,.002,.0002],[0,i*.5,.00015],'.44 .47 .48')+
                 box([.002,6,.0002],[i*.5,0,.00015],'.44 .47 .48') for i in range(-6,7))
    text = f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/SpiderBot.proto"
WorldInfo {{ title "SpiderBot HEX-24 Terrain Recon" basicTimeStep {cfg['time_step_ms']}
  coordinateSystem "ENU" gravity 9.81 randomSeed 42
  contactProperties [ ContactProperties {{ material1 "robot" material2 "floor"
    coulombFriction [ {info.get('friction', cfg['friction'])} ] bounce 0 softCFM 0.00001
    bumpSound "" rollSound "" slideSound "" }} ]
}}
Viewpoint {{ position {vec(eye)} orientation {vec(camera_rotation(eye, [0,0,.14]))}
  near 0.005 follow "SpiderBot" }}
Background {{ skyColor [ .10 .12 .15 ] }}
DirectionalLight {{ direction -.3 .4 -1 intensity 1.8 castShadows TRUE }}
DirectionalLight {{ direction .5 -.5 -1 intensity .7 }}
DEF FLOOR Solid {{ translation 0 0 {floor_top-.01} name "floor" contactMaterial "floor"
  children [ Shape {{ appearance {appearance('.38 .41 .43')}
    geometry Box {{ size {floor_size} {floor_size} .02 }} }} ]
  boundingObject Box {{ size {floor_size} {floor_size} .02 }}
}}
Group {{ children [ {grid} ] }}
{''.join(obstacles)}
DEF SPIDER SpiderBot {{ customData {data}
  translation {vec(info.get('initial_translation',[0,0,cfg['stance_height']+cfg['foot_radius']]))}
  rotation {vec(info.get('initial_rotation',[0,0,1,0]))}
  massScale {info.get('mass_scale',cfg['mass_scale'])}
  torqueLimit {info.get('max_torque',cfg['max_torque'])}
}}
Robot {{ name "test_supervisor" supervisor TRUE controller "test_supervisor"
  customData {data}
  children [ Emitter {{ name "command_emitter" channel 1 }}
    Receiver {{ name "telemetry_receiver" channel 2 }} ]
}}
'''
    path.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    cfg = load_config()
    build_proto(cfg)
    write_world(ROOT / "worlds" / "spider_demo.wbt", cfg)
    write_world(ROOT / "worlds" / "recon_arena.wbt", cfg, {"scenario":"interactive","recon_arena":True})
    write_world(ROOT / "worlds" / "recon_auto.wbt", cfg, {"scenario":"interactive","recon_arena":True,"auto":True})
    write_world(ROOT / "worlds" / "terrain_lab.wbt",cfg,{"scenario":"interactive","terrain":True,'terrain_kind':'terrain_course','mission_goal':[3.7,0.]})
    write_world(ROOT / "worlds" / "terrain_demo.wbt",cfg,{"scenario":"interactive","terrain":True,'terrain_kind':'terrain_steps','demo_walk':True})
    for kind in ('terrain_gap','terrain_deep_gap','terrain_rubble','terrain_slope_up_5','terrain_slope_down_5','terrain_slope_up_10','terrain_slope_down_10'):
        info={'scenario':'interactive','terrain':True,'terrain_kind':kind}
        if kind=='terrain_gap':info['initial_translation']=[0,0,cfg['stance_height']+cfg['foot_radius']+.025]
        if kind.startswith('terrain_slope_down'):
            info['initial_translation']=[0,0,cfg['stance_height']+cfg['foot_radius']+math.sin(math.radians(int(kind.rsplit('_',1)[-1])))]
        write_world(ROOT/'worlds'/f'{kind}.wbt',cfg,info)
    python_path = sys.executable
    for name in ("spider_controller", "test_supervisor",'single_leg_controller'):
        (ROOT / "controllers" / name / "runtime.ini").write_text(
            f"[python]\nCOMMAND = {python_path}\n", encoding="utf-8")
    print(f"Built HEX-24 local model; total mass = {cfg['body_mass'] + len(LEGS)*sum(cfg['link_masses']):.3f} kg")
