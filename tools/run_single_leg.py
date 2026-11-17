"""Build the same real leg in a vertical guided loading fixture."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from build_model import load_config,leg_model,camera_rotation,vec

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',default='results/v3-single-leg')
    args=parser.parse_args()
    cfg=load_config()
    directory=(ROOT/args.output).resolve();directory.mkdir(parents=True,exist_ok=True)
    proto='''#VRML_SIM R2025a utf8
# template language: javascript
PROTO SingleLeg [ field SFFloat massScale 1 field SFFloat torqueLimit 2.4
 field SFFloat loadMass .45 field SFString customData "{}" ] {
 Solid { children [ SliderJoint { jointParameters JointParameters { axis 0 0 1 minStop -.04 maxStop .04 dampingConstant .05 }
 endPoint Robot { translation 0 0 .117 name "Guided leg fixture" supervisor TRUE controller "single_leg_controller"
 customData IS customData children [
 Shape { appearance PBRAppearance { baseColor .2 .3 .35 } geometry Box { size .12 .1 .04 } }
 LEG
 ] boundingObject Box { size .12 .1 .04 } physics Physics { density -1 mass IS loadMass } }
 } ] }
}
'''.replace('LEG',leg_model('ML',cfg))
    (ROOT/'protos'/'SingleLeg.proto').write_text(proto)
    results=[]
    for load in (.3,.6,.72):
        data=json.dumps(json.dumps({'load_kg':load,'result_dir':str(directory)}))
        eye=[.6,-.55,.4]
        world=f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/SingleLeg.proto"
WorldInfo {{ basicTimeStep 8 coordinateSystem "ENU" gravity 9.81 randomSeed 42
 contactProperties [ ContactProperties {{ material1 "robot" material2 "floor" coulombFriction [ .8 ] softCFM .00001 }} ] }}
Viewpoint {{ position {vec(eye)} orientation {vec(camera_rotation(eye,[0,.1,.1]))} }}
Background {{ skyColor [ .1 .12 .15 ] }} DirectionalLight {{ direction -.3 .4 -1 intensity 2 }}
Solid {{ translation 0 0 -.01 contactMaterial "floor" children [ Shape {{ appearance PBRAppearance {{ baseColor .4 .4 .4 }} geometry Box {{ size 2 2 .02 }} }} ] boundingObject Box {{ size 2 2 .02 }} }}
SingleLeg {{ loadMass {load-sum(cfg['link_masses'])} customData {data} }}
'''
        path=ROOT/'worlds'/'single_leg_load.wbt';path.write_text(world)
        completed=subprocess.run([r'D:\Webots\msys64\mingw64\bin\webots.exe','--batch','--mode=fast','--minimize','--stdout','--stderr',str(path)],capture_output=True,timeout=180)
        (directory/f'{load:.2f}kg.log').write_bytes(completed.stdout+completed.stderr)
        result_path=directory/f'single-leg-{load:.2f}kg.json'
        result=json.loads(result_path.read_text()) if result_path.exists() else {'load_kg':load,'passed':False,'error':'No result'}
        results.append(result);print(json.dumps(result),flush=True)
    (directory/'summary.json').write_text(json.dumps(results,indent=2))
    return 0 if all(x['passed'] for x in results) else 1
if __name__=='__main__':sys.exit(main())
