"""Isaac Sim 5.1 Script Editor entry, not a lerobot Python entry.
Creates a new in-memory stage. Original USD remains untouched.
Pure planar kinematics + analytic lidar. No RTX sensor or roller dynamics.
"""
import asyncio
import csv
from datetime import datetime
import json
from pathlib import Path
import sys
import time
import urllib.request

HERE=Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0,str(HERE))
import numpy as np
import importlib
import parking_math
importlib.reload(parking_math)
from parking_math import (advance,bounded_action,encode_scan,inside_goal,
                          lidar,stopped,validate_config)


def http(url,payload=None,timeout=3.):
    data=None if payload is None else json.dumps(payload,allow_nan=False).encode()
    request=urllib.request.Request(url,data=data,headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(request,timeout=timeout) as response:
        return json.load(response)


async def main():
    import omni.kit.app
    import omni.usd
    import omni.ui as ui
    import omni.timeline
    from pxr import Usd,UsdGeom,UsdLux,UsdPhysics,Gf,Sdf

    root=HERE.parent
    cfg=json.loads((HERE/'setup.json').read_text(encoding='utf-8'))
    validate_config(cfg)
    model=(root/cfg['robot_usd']).resolve()
    if not model.is_file():
        raise FileNotFoundError(f'Robot USD missing: {model}. Edit isaac_parking/setup.json')
    loop=asyncio.get_running_loop()
    async def rpc(endpoint,payload=None):
        return await loop.run_in_executor(None,lambda:http(
            cfg['server_url']+endpoint,payload,cfg['request_timeout_seconds']))

    health=await rpc('/health')
    if not health.get('ready') or health.get('observation_dim')!=200:
        raise RuntimeError(f'Unexpected ACT server: {health}')
    print('[ACT SIM] Server connected:',health)

    source=Usd.Stage.Open(str(model))
    if source is None:raise RuntimeError('Cannot open robot.usd')
    if abs(UsdGeom.GetStageMetersPerUnit(source)-1.0)>1e-6:
        raise RuntimeError('USD stage units are not meters. Check import scale before simulation.')
    chosen=source.GetPrimAtPath(cfg['robot_prim_in_usd'])
    if not chosen.IsValid():
        matches=[p for p in source.Traverse() if p.GetName()=='mentorpi_m1_parking']
        if len(matches)==1:chosen=matches[0]
        else:
            candidate=source.GetDefaultPrim()
            if candidate.IsValid() and candidate.GetName() not in ['World','world']:
                chosen=candidate
            else:
                candidates=[str(p.GetPath()) for p in source.Traverse() if p.IsA(UsdGeom.Xform)][:25]
                raise RuntimeError('Cannot identify robot-only prim. Set robot_prim_in_usd in setup.json. Candidates: '+str(candidates))
    robot_subpath=str(chosen.GetPath())
    print('[ACT SIM] Referencing:',model,robot_subpath)

    # Save current work BEFORE running: this opens a new stage for the test.
    omni.timeline.get_timeline_interface().stop()
    await omni.usd.get_context().new_stage_async()
    stage=omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.0)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    world=UsdGeom.Xform.Define(stage,'/World')
    stage.SetDefaultPrim(world.GetPrim())
    UsdPhysics.Scene.Define(stage,'/World/PhysicsScene')
    light=UsdLux.DomeLight.Define(stage,'/World/Light')
    light.CreateIntensityAttr(900.)

    def cube(path,position,scale,color):
        obj=UsdGeom.Cube.Define(stage,path)
        obj.CreateSizeAttr(1.)
        transform=UsdGeom.Xformable(obj)
        transform.AddTranslateOp().Set(Gf.Vec3d(*map(float,position)))
        transform.AddScaleOp().Set(Gf.Vec3f(*map(float,scale)))
        obj.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return obj

    x0,x1,y0,y1=cfg['room']
    cube('/World/Floor',[(x0+x1)/2,(y0+y1)/2,-.025],
         [x1-x0+.4,y1-y0+.4,.05],[.65,.68,.72])
    for i,b in enumerate(cfg['obstacles']):
        a,z,c,d=b;h=cfg['obstacle_height']
        cube(f'/World/Obstacles/Box_{i}',[(a+z)/2,(c+d)/2,h/2],
             [z-a,d-c,h],[.42,.46,.52])
    if cfg.get('use_room_boundary', True):
        # Room walls also appear in analytic lidar; use the same coordinates.
        for i,b in enumerate([[x0-.025,x0,y0,y1],[x1,x1+.025,y0,y1],
                               [x0,x1,y0-.025,y0],[x0,x1,y1,y1+.025]]):
            a,z,c,d=b;h=cfg['obstacle_height']
            cube(f'/World/Room/Wall_{i}',[(a+z)/2,(c+d)/2,h/2],
                 [z-a,d-c,h],[.75,.77,.8])
    a,z,c,d=cfg['goal']
    cube('/World/Goal',[(a+z)/2,(c+d)/2,.001],[z-a,d-c,.002],[.12,.55,.20])

    wrapper=UsdGeom.Xform.Define(stage,'/World/M1')
    visual=stage.DefinePrim('/World/M1/Visual','Xform')
    visual.GetReferences().AddReference(str(model),Sdf.Path(robot_subpath))
    await omni.kit.app.get_app().next_update_async()
    # Disable imported physics ONLY on this temporary visual reference.
    # Moving a visual wrapper is deliberate kinematics, not wheel-drive physics.
    for prim in Usd.PrimRange(visual):
        if prim.IsInstance():prim.SetInstanceable(False)
    for prim in Usd.PrimRange(visual):
        if prim.IsA(UsdGeom.Xformable):
            UsdGeom.Xformable(prim).SetResetXformStack(False)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Set(False)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).GetJointEnabledAttr().Set(False)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)

    xf=UsdGeom.Xformable(wrapper)
    translate=xf.AddTranslateOp()
    orient=xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    cloud=UsdGeom.Points.Define(stage,'/World/LidarHits')
    cloud.CreateDisplayColorAttr([Gf.Vec3f(1.,.5,.05)])
    cloud.CreateWidthsAttr([.008])
    cloud.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    outline=UsdGeom.BasisCurves.Define(stage,'/World/CollisionFootprint')
    outline.CreateTypeAttr('linear')
    outline.CreateCurveVertexCountsAttr([5])
    outline.CreateWidthsAttr([.006])
    outline.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    outline.CreateDisplayColorAttr([Gf.Vec3f(.1,.6,1.)])

    try:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([1.8,2.2,2.4]),target=np.array([0.,.1,0.]))
    except Exception as exc:
        print('[ACT SIM] Set view manually if needed:',exc)

    control={'run':False,'reset':False,'quit':False}
    window=ui.Window('ACT Parking - KINEMATIC TEST',width=510,height=230)
    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label('Ideal kinematics + synthetic planar LiDAR. No robot commands.')
            ui.Label('Layout is illustrative: match setup.json to your real setup.')
            status=ui.Label('PAUSED - press Run to start')
            with ui.HStack():
                ui.Button('Run / Pause',clicked_fn=lambda:control.update(run=not control['run']))
                ui.Button('Reset trial',clicked_fn=lambda:control.update(reset=True,run=False))
                ui.Button('Stop test',clicked_fn=lambda:control.update(quit=True,run=False))
            ui.Label('Do NOT use timeline Play. Control trial with these buttons.')
    # Hold UI references while asynchronous trial is active.
    globals()['_ACT_PARKING_WINDOW']=window

    logroot=root/'outputs/sim_eval'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    logroot.mkdir(parents=True)
    (logroot/'setup_used.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8')
    (logroot/'policy_used.json').write_text(json.dumps(health,indent=2),encoding='utf-8')
    logfile=open(logroot/'trajectory.csv','w',newline='',encoding='utf-8')
    writer=csv.writer(logfile)
    writer.writerow(['trial','t','x','y','yaw','raw_vx','raw_vy','raw_wz',
                     'vx','vy','wz','inside_goal','hold_s','collision',
                     'inference_ms','roundtrip_ms','state'])
    trial=0;pose=np.array(cfg['start'],float);sim_t=0.;hold=0.;last_tick=0.;finished=False
    seq=0

    def draw():
        from parking_math import footprint
        translate.Set(Gf.Vec3d(float(pose[0]),float(pose[1]),cfg['visual_z']))
        orient.Set(Gf.Quatd(float(np.cos(pose[2]/2)),Gf.Vec3d(0,0,float(np.sin(pose[2]/2)))))
        ranges,origin,directions=lidar(pose,cfg)
        points=origin+directions*ranges[:,None]
        valid=np.isfinite(points).all(axis=1)
        cloud.GetPointsAttr().Set([Gf.Vec3f(float(x),float(y),cfg['lidar_height']) for x,y in points[valid]])
        f=footprint(pose,cfg['body_length'],cfg['body_width'])
        f=np.vstack([f,f[0]])
        outline.GetPointsAttr().Set([Gf.Vec3f(float(x),float(y),.012) for x,y in f])
        return ranges

    try:
        await rpc('/reset',{})
        draw()
        print('[ACT SIM] Ready. Use ACT Parking buttons. Logs:',logroot)
        while not control['quit']:
            await omni.kit.app.get_app().next_update_async()
            if control['reset']:
                control.update(reset=False,run=False)
                await rpc('/reset',{})
                trial+=1;pose=np.array(cfg['start'],float);sim_t=0.;hold=0.;finished=False
                draw();status.text=f'Trial {trial}: PAUSED. Press Run.'
                continue
            if finished:
                control['run']=False
                continue
            if not control['run']:
                last_tick=time.perf_counter()
                continue
            if time.perf_counter()-last_tick<cfg['dt']:
                continue
            last_tick=time.perf_counter()
            ranges,_,_=lidar(pose,cfg)
            observation=encode_scan(ranges,cfg).tolist()
            seq+=1;t0=time.perf_counter()
            try:
                response=await rpc('/predict',{'observation':observation,'sequence':seq})
                if response.get('sequence')!=seq:raise ValueError('Response sequence mismatch')
                raw_action=np.asarray(response['action'],float)
                action=bounded_action(raw_action,cfg)
            except Exception as exc:
                control['run']=False
                status.text='PAUSED: ACT connection/action error. See Console.'
                print('[ACT SIM] Request failed, no motion applied:',repr(exc))
                continue
            roundtrip_ms=(time.perf_counter()-t0)*1000
            # Ignore in-flight actions after operator pauses/resets/stops.
            if not control['run'] or control['reset'] or control['quit']:
                continue
            pose,hit=advance(pose,action,cfg)
            sim_t+=cfg['dt']
            inside=inside_goal(pose,cfg)
            hold=hold+cfg['dt'] if inside and stopped(action,cfg) and not hit else 0.
            success=hold+1e-8>=cfg['hold_seconds']
            state='COLLISION' if hit else ('SUCCESS' if success else ('TIMEOUT' if sim_t>=cfg['max_trial_seconds'] else 'RUNNING'))
            draw()
            status.text=f'{state} | t={sim_t:.1f}s | hold={hold:.1f}s | vx={action[0]:+.3f}, vy={action[1]:+.3f}'
            writer.writerow([trial,sim_t,*pose,*raw_action,*action,inside,hold,hit,
                             response.get('inference_ms'),roundtrip_ms,state])
            logfile.flush()
            if seq%10==0:
                print('[ACT SIM]',status.text,f'| ACT {roundtrip_ms:.1f} ms')
            if state!='RUNNING':
                finished=True;control['run']=False
                print('[ACT SIM]',state,'Trial:',trial,'Logs:',logroot)
    finally:
        logfile.close()
        control['run']=False
        print('[ACT SIM] Test stopped. Logs:',logroot)


# Re-running in the Script Editor cancels only the previous test task.
previous=globals().get('_ACT_PARKING_TASK')
if previous is not None and not previous.done():
    previous.cancel()

_ACT_PARKING_TASK=asyncio.ensure_future(main())
def report_error(task):
    if task.cancelled():return
    error=task.exception()
    if error is not None:
        import traceback
        traceback.print_exception(type(error),error,error.__traceback__)
_ACT_PARKING_TASK.add_done_callback(report_error)
