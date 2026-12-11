"""Low-speed multi-mode DWA. Local observations only; World is a simulation pose.

No global planner, map/SLAM registration or automatic escape from unseen ground.
"""
import math
import numpy as np
from traversability import evaluate
from point_memory import voxel_indices

RADIUS = .075
LENGTH = .530
TRACK = .312
ACCEL = .30
MAX_SPEED = .5
DT = .20
PIVOT = math.atan2(LENGTH, TRACK)


def twist(mode, speed, angle):
    if mode == '4':
        return np.array([0., 0., speed / math.hypot(LENGTH/2, TRACK/2)])
    if mode in ('2', '3'):
        return np.array([speed*math.cos(angle), speed*math.sin(angle), 0.])
    return np.array([speed, 0., speed*math.tan(angle)/LENGTH])


def joints(mode, speed, angle):
    if mode == '4':
        return [-PIVOT, PIVOT, PIVOT, -PIVOT], [-speed/RADIUS]*4
    angles = [angle]*4 if mode in ('2','3') else [angle,angle,0.,0.]
    # Preserve the tested teleop signs, including mirrored right wheel axes.
    rate = -speed/RADIUS
    return angles, [rate,-rate,rate,-rate]


def assess(points, pose, com, speed, envelopes):
    x,y,yaw = pose
    c,s = math.cos(yaw),math.sin(yaw)
    shifted = points.copy()
    shifted[:,:2] = (points[:,:2]-[x,y]) @ np.array([[c,-s],[s,c]])
    return evaluate(shifted,0.,com,speed,envelopes)


def rollout(points, com, envelopes, mode, speed, angle):
    """Check the complete footprint, antenna swept volume and braking tail."""
    pose = np.zeros(3)
    trajectory = [pose.tolist()]
    previous_z = None
    penalty = 0.
    # Conservative constant target speed prediction, plus a braking tail.
    for t in np.arange(0.,2.+abs(speed)/ACCEL+DT,DT):
        v = speed if t <= 2. else math.copysign(max(0.,abs(speed)-ACCEL*(t-2.)),speed)
        vel = twist(mode,v,angle)
        c,s = math.cos(pose[2]),math.sin(pose[2])
        pose[:2] += np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]])*DT
        pose[2] += vel[2]*DT
        result = assess(points,pose,com,abs(v),envelopes)
        if result['state'] in ('red','unknown'):
            return None
        if previous_z is not None and abs(result['z']-previous_z)>.045:
            return None
        previous_z = result['z']
        penalty += .025 if result['state']=='yellow' else 0.
        trajectory.append(pose.tolist())
    return pose,penalty,trajectory


def plan(report, goal, current_mode='1'):
    points = np.asarray(report.get('points_local',[]),dtype=float).reshape(-1,3)
    if len(points)<20 or not np.isfinite(points).all():
        return dict(state='blocked',reason='Sem cobertura de terreno',speed=0.)
    # Keep one measured point per 2 cm voxel, without inventing ground in gaps.
    indices=voxel_indices(points,.02)
    points=points[indices]
    origin=np.asarray(report['pose_world'])
    c,s=math.cos(origin[2]),math.sin(origin[2])
    target=(np.asarray(goal[:2])-origin[:2]) @ np.array([[c,-s],[s,c]])
    distance=float(np.linalg.norm(target))
    heading_error=math.atan2(math.sin(goal[2]-origin[2]),math.cos(goal[2]-origin[2])) if len(goal)==3 else 0.
    if distance<.25 and abs(heading_error)<math.radians(5):
        if report.get('speed_mps',0.)>.04 or abs(report['yaw_rate'])>.08:
            return dict(state='braking',reason='Parar no waypoint',speed=0.)
        return dict(state='arrived',reason='Destino atingido',speed=0.)
    com=np.asarray(report['com_m'])
    envelopes=[dict(name=e['name'],low=np.asarray(e['low']),high=np.asarray(e['high'])) for e in report['envelopes']]
    if not envelopes:
        return dict(state='blocked',reason='Sem envelopes das antenas',speed=0.)
    initial=assess(points,[0.,0.,0.],com,0.,envelopes)
    if initial['state']=='unknown':
        nearest=float(np.min(np.linalg.norm(points[:,:2],axis=1)))
        return dict(state='blocked',reason=f'Zona cega junto ao robo: {initial["reason"]}. Leitura mais proxima a {nearest:.2f} m',
                    speed=0.,blocker='near_field_unknown',nearest_observation_m=nearest,
                    goal_local=target.tolist())
    measured=np.asarray([*report['velocity_local'],report['yaw_rate']])
    if distance<.25:
        if np.linalg.norm(measured[:2])>.04:
            return dict(state='braking',reason='Travar antes da orientacao final',speed=0.)
        speed=float(np.clip(heading_error*.12,-.06,.06))
        if abs(twist('4',speed,0.)[2]-measured[2])>.25:
            return dict(state='braking',reason='Reduzir rotacao',speed=0.)
        result=rollout(points,com,envelopes,'4',speed,0.)
        if result is None:
            return dict(state='blocked',reason='Sem espaco observado para orientar no waypoint',speed=0.,blocker='final_heading')
        return dict(state='tracking',reason='Orientar no waypoint',mode='4',speed=speed,angle=0.,path=result[2],heading_error_deg=math.degrees(heading_error))
    best=None
    for mode,angles in [('1',[-.45,0.,.45]),('2',[-.5,.5]),('3',[math.pi/2]),('4',[0.])]:
        # A different kinematic mode is considered only when almost stopped.
        if mode!=current_mode and np.linalg.norm(measured[:2])>.04:
            continue
        for angle in angles:
            for speed in (-.12,-.06,.06,.12,.20,.30,.40,.50):
                if mode=='4' and abs(speed)>.12:
                    continue
                candidate=twist(mode,speed,angle)
                # Dynamic window centred on measured velocity (250 ms cycle).
                if np.linalg.norm(candidate[:2]-measured[:2])>ACCEL*.25+.015:
                    continue
                if abs(candidate[2]-measured[2])>.25:
                    continue
                result=rollout(points,com,envelopes,mode,speed,angle)
                if result is None:
                    continue
                end,risk,path=result
                progress=distance-float(np.linalg.norm(target-end[:2]))
                bearing=math.atan2(target[1]-end[1],target[0]-end[0])
                heading_gain=abs(math.atan2(target[1],target[0]))-abs(math.atan2(math.sin(bearing-end[2]),math.cos(bearing-end[2])))
                score=progress+.15*heading_gain-risk-(.035 if mode!=current_mode else 0.)
                if score<=.005:
                    continue
                if best is None or score>best['score']:
                    best=dict(state='reverse' if speed<0 and mode!='4' else 'tracking',reason='Trajetoria observada e admissivel',
                              mode=mode,speed=speed,angle=angle,score=score,path=path)
    return best or dict(state='blocked',reason='Sem trajetoria segura com progresso; parar',speed=0.)
