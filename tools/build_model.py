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


def appearance(color, roughness=0.7, metalness=0.2):
    return f"PBRAppearance {{ baseColor {color} roughness {roughness} metalness {metalness} }}"


def box(size,translation,color,rotation="0 0 1 0"):
    return f'''Pose {{ translation {vec(translation)} rotation {rotation} children [
      Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(size)} }} }} ] }}'''


def joint_housing(look=None):
    if not look:
        return f'''Shape {{ appearance {appearance('.16 .19 .21')} geometry Sphere {{ radius .018 subdivision 2 }} }}
      Pose {{ translation 0 -.018 0 rotation 1 0 0 1.570796 children [
        Shape {{ appearance {appearance('.55 .58 .58')} geometry Cylinder {{ radius .010 height .004 subdivision 12 }} }} ] }}'''
    # Bit-style radial actuator disc: dark shell, pale rim, orange hub cap, six spokes.
    spokes = ''.join(
        f'''Pose {{ translation 0 -.0215 0 rotation 0 1 0 {angle} children [
          Shape {{ appearance {appearance(look["steel"], 0.4, 0.55)} geometry Box {{ size .031 .003 .0028 }} }} ] }}'''
        for angle in (0.0, 1.0471975512, 2.0943951024)
    )
    return f'''Shape {{ appearance {appearance(look["chassis"], 0.35, 0.55)} geometry Sphere {{ radius .017 subdivision 2 }} }}
      Pose {{ translation 0 -.019 0 rotation 1 0 0 1.570796 children [
        Shape {{ appearance {appearance(look["joint"], 0.35, 0.6)} geometry Cylinder {{ radius .016 height .004 subdivision 20 }} }}
        Shape {{ appearance {appearance(look["armor"], 0.34, 0.45)} geometry Cylinder {{ radius .0135 height .0046 subdivision 20 }} }}
        Shape {{ appearance {appearance(look["accent"], 0.4, 0.35)} geometry Cylinder {{ radius .006 height .0052 subdivision 16 }} }} ] }}
      {spokes}'''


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
    look=cfg.get('look')
    foot=cfg.get('foot')
    if look:
        coxa_c,femur_c,tibia_c=look['chassis'],look['armor'],look['armor']
        housing=joint_housing(look)
        coxa_cover=box([a*.82,.032,.008],[a*.5,0,.016],look['armor'])
        femur_plate=''
        femur_cover=(box([b*.72,.036,.009],[b*.46,0,.019],look['armor'])+'\n                  '
                     +box([b*.34,.010,.002],[b*.46,0,.0242],look['accent'])+'\n                  '
                     +box([b*.55,.004,.018],[b*.48,.0165,-.001],look['chassis']))
        tibia_cover=(box([c-rod,.026,.007],[(c+rod)/2,0,.011],look['armor'])+'\n                        '
                     +box([(c-rod)*.42,.008,.002],[(c+rod)/2,0,.0158],look['accent']))
        tibia_ridge_c=look['steel']; tibia_side_c=look['chassis']
        ankle_carriage_c=look['steel']; ankle_shell_c=look['joint']
    else:
        coxa_c,femur_c,tibia_c='.20 .24 .27','.39 .43 .43','.16 .20 .22'
        housing=joint_housing()
        coxa_cover=femur_cover=tibia_cover=''
        femur_plate=box([b*.65,.032,.006],[b*.48,0,.018],'.23 .31 .29')
        tibia_ridge_c='.48 .53 .55'; tibia_side_c='.38 .52 .50'
        ankle_carriage_c='.45 .5 .51'; ankle_shell_c='.4 .47 .48'
    toe_mass=0.0
    if foot:
        toe=foot['toe']; heel=foot['heel']
        toe_len=float(toe['length']); toe_w=float(toe['width']); toe_t=float(toe['thickness'])
        toe_mass=float(toe['mass']); jx,jy,jz=(float(v) for v in toe['hinge'])
        pad_t=float(pad[2]); rubber_t=float(heel.get('rubber',.003))
        heel_len=float(pad[0])-toe_len; heel_cx=-float(pad[0])/2+heel_len/2
        mat=foot.get('contact_material','foot')
        rubber=look['rubber'] if look else '.02 .022 .025'
        foot_armor=look['armor'] if look else '.4 .47 .48'
        foot_accent=look['accent'] if look else '.95 .48 .10'
        prong_w=(toe_w-.004)/2; toe_y=(.004+prong_w)/2
        heel_vis=(box([heel_len,pad[1],rubber_t],[heel_cx,0,-pad_t+rubber_t/2],rubber)+'\n                              '
                  +box([heel_len,pad[1],pad_t-rubber_t],[heel_cx,0,-(pad_t-rubber_t)/2],foot_armor)+'\n                              '
                  +box([.004,pad[1]*.9,.004],[heel_cx-heel_len/2+.004,0,-.004],foot_accent))
        prongs=''.join(box([toe_len,prong_w,toe_t],[toe_len/2,sign*toe_y,-.001],foot_armor) for sign in (-1,1))
        toe_joint=f'''HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {jx} {jy} {jz}
                              minStop {toe['min']} maxStop {toe['max']} springConstant {toe['spring']} dampingConstant {toe['damping']} }}
                            device [ PositionSensor {{ name "{leg}_toe_sensor" }} ]
                            endPoint Solid {{ translation {jx} {jy} {jz} name "{leg}_toe" contactMaterial "{mat}" children [
                              {prongs}
                            ] boundingObject Pose {{ translation {toe_len/2} 0 -.001 children [ Box {{ size {toe_len} {toe_w} {toe_t} }} ] }}
                            physics {physics(toe_mass)} }} }}'''
        foot_children=heel_vis+'\n                              '+toe_joint
        foot_bounds=f'''Pose {{ translation {heel_cx} 0 {-pad_t/2} children [ Box {{ size {heel_len} {pad[1]} {pad_t} }} ] }}'''
        foot_body_mass=cfg['foot_mass']-.002-toe_mass
    else:
        foot_children='\n                              '.join([
            box([.028,.025,.006],[0,0,-.003],'.25 .3 .32'),
            box([.038,.030,.006],[0,0,-.009],'.08 .1 .11'),
            ''.join(box([.015,.005,.004],[.016,y,-.008],'.48 .53 .5') for y in (-.011,0,.011)),
            box([.006,.026,.004],[-.016,0,-.009],'.12 .16 .17'),
        ])
        foot_bounds=f'Pose {{ translation 0 0 {-pad[2]/2} children [ Box {{ size {vec(pad)} }} ] }}'
        foot_body_mass=cfg['foot_mass']-.002
    foot_mat=foot.get('contact_material','robot') if foot else 'robot'
    return f'''
    Pose {{ translation {hx} {hy} 0 rotation 0 0 1 {BASE_YAW[leg]} children [
      HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 0 1 position 0
        minStop {limits[0][0]} maxStop {limits[0][1]} dampingConstant 0.001 }}
        {motor(leg, 'hip_yaw', cfg, 0)}
        endPoint DEF {leg}_COXA Solid {{ name "{leg}_coxa" contactMaterial "robot"
          children [ {segment(a, .028, coxa_c)} {coxa_cover} {housing}
            HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {a} 0 0
              position {q[1]} minStop {limits[1][0]} maxStop {limits[1][1]} dampingConstant 0.001 }}
              {motor(leg, 'hip_pitch', cfg, 1)}
              endPoint DEF {leg}_FEMUR Solid {{ translation {a} 0 0 rotation 0 1 0 {q[1]}
                name "{leg}_femur" contactMaterial "robot"
                children [ {segment(b, .028, femur_c)} {housing} {femur_plate}
                  {femur_cover}
                  HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {b} 0 0
                    position {q[2]} minStop {limits[2][0]} maxStop {limits[2][1]} dampingConstant 0.001 }}
                    {motor(leg, 'knee_pitch', cfg, 2)}
                    endPoint DEF {leg}_TIBIA TouchSensor {{ translation {b} 0 0 rotation 0 1 0 {q[2]}
                      name "{leg}_tibia_contact" type "bumper" contactMaterial "robot"
                      children [ {segment(rod, .024, tibia_c)} {housing}
                        {box([c-rod,.008,.008],[(c+rod)/2,0,0],tibia_ridge_c)}
                        {box([c*.65,.006,.005],[c*.5,-.014,0],tibia_side_c)}
                        {tibia_cover}
                        SliderJoint {{ jointParameters JointParameters {{ axis 1 0 0
                            minStop {cfg['suspension_limits'][0]} maxStop {cfg['suspension_limits'][1]}
                            springConstant {cfg['suspension_spring']} dampingConstant {cfg['suspension_damping']} }}
                          device [ PositionSensor {{ name "{leg}_suspension_sensor" }} ]
                          endPoint Solid {{ translation {c} 0 0 name "{leg}_ankle_carriage"
                            children [ Shape {{ appearance {appearance(ankle_carriage_c)} geometry Sphere {{ radius .004 subdivision 2 }} }}
                        Hinge2Joint {{ jointParameters HingeJointParameters {{ axis 0 1 0
                            position {-q[1]-q[2]} minStop -2.9 maxStop 1.3 dampingConstant .003
                            }}
                          jointParameters2 JointParameters {{ axis 1 0 0 minStop -.4 maxStop .4 springConstant .12 dampingConstant .008 }}
                          device [ RotationalMotor {{ name "{leg}_ankle_pitch" minPosition -2.9 maxPosition 1.3
                            maxTorque {cfg['ankle_max_torque']} maxVelocity 6 controlPID 15 0 0 sound "" }}
                            PositionSensor {{ name "{leg}_ankle_pitch_sensor" }} ]
                          device2 [ PositionSensor {{ name "{leg}_ankle_roll_sensor" }} ]
                          endPoint Solid {{ rotation 0 1 0 {-q[1]-q[2]} name "{leg}_ankle_shell" children [
                              Shape {{ appearance {appearance(ankle_shell_c)} geometry Sphere {{ radius {cfg.get("ankle_shell_radius",.009)} subdivision 2 }} }}
                            DEF {leg}_FOOT TouchSensor {{
                            name "{leg}_foot_contact" type "force-3d" lookupTable [] contactMaterial "{foot_mat}" children [
                              {foot_children}
                            ] boundingObject {foot_bounds}
                            physics {physics(foot_body_mass)} }}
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
