"""Adapter used by the sole joint-command owner, KeyboardController."""
import json
import time
from pathlib import Path
import numpy as np
from local_dwa import plan,joints,rollout
from mission import validate_waypoints

ROOT=Path(__file__).resolve().parent


class Autonomy:
    def __init__(self):
        self.enabled=False
        self.goal=None
        self.mode='1'
        self.last_plan=0.
        self.result=dict(state='manual',reason='Controlo manual')
        self.angles=[0.]*4
        self.speeds=[0.]*4
        self.recovery_start=None
        self.recovery_used=False
        self.last_goal=None
        self.recovery_time=0.
        self.waypoints=[]
        self.waypoint_index=0

    def start_mission(self,items):
        waypoints=validate_waypoints(items)
        self.cancel()
        self.waypoints=waypoints
        self.waypoint_index=0
        self.goal=list(waypoints[0])
        self.enabled=True
        self.last_plan=0.

    def cancel(self):
        self.enabled=False
        self.goal=None
        self.waypoints=[]
        self.waypoint_index=0
        self.last_goal=None
        self.recovery_start=None
        self.speeds=[0.]*4
        self.result=dict(state='manual',reason='Controlo manual')

    def step(self, positions, joints_age):
        now=time.time()
        if not self.enabled:
            return None
        try:
            report=json.loads((ROOT/'terrain_preview.json').read_text())
            if not 0<=now-report['timestamp']<1.2 or joints_age>.6:
                raise ValueError('Leitura de terreno ou joints desatualizada')
            if self.goal is None:
                raise ValueError('Escolhe um destino World')
            if self.last_goal!=self.goal:
                self.recovery_used=False
                self.recovery_start=None
                self.last_goal=list(self.goal)
            if now-self.last_plan>=.25:
                self.result=plan(report,self.goal,self.mode)
                if self.result['state']=='arrived':
                    self.recovery_start=None
                    if self.waypoints:
                        self.waypoint_index+=1
                        if self.waypoint_index==len(self.waypoints):
                            self.enabled=False
                            self.result=dict(state='completed',reason='Missao concluida',speed=0.)
                        else:
                            self.goal=list(self.waypoints[self.waypoint_index])
                            self.result=dict(state='waypoint_reached',reason='Avancar para o proximo waypoint',speed=0.)
                elif self.result['state']=='blocked' or self.recovery_start is not None:
                    self.try_recovery(report)
                self.last_plan=now
                if time.time()-report['timestamp']>=1.2 or time.time()-now>.5:
                    raise ValueError('Planeamento excedeu o prazo; travar')
            if self.result['state'] not in ('tracking','reverse'):
                return self.angles,[0.]*4
            desired,drive=joints(self.result['mode'],self.result['speed'],self.result['angle'])
            aligned=all(name in positions and abs(positions[name]-value)<.08 for name,value in zip(
                ['fl_steering','fr_steering','rl_steering','rr_steering'],desired))
            stopped=report['speed_mps']<.04 and abs(report['yaw_rate'])<.08
            if not aligned:
                # Brake with the old steering first, then steer without propulsion.
                if stopped:
                    self.angles=desired
                self.result['phase']='alinhar rodas' if stopped else 'travar para mudar direcao'
                return self.angles,[0.]*4
            self.mode=self.result['mode']
            self.angles=desired
            self.result['phase']='movimento'
            return desired,drive
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.result=dict(state='blocked',reason=str(error))
            return self.angles,[0.]*4

    def try_recovery(self, report):
        if self.result.get('blocker') in ('near_field_unknown','final_heading'):
            # Reversing is not a remedy for missing observations at the wheels.
            return
        if self.result.get('state')!='blocked':
            self.result=dict(state='blocked',reason='Recuo interrompido: verificar cobertura e velocidade',speed=0.)
        position=np.asarray(report['pose_world'][:2])
        if self.recovery_start is not None and (np.linalg.norm(position-self.recovery_start)>=.35 or time.time()-self.recovery_time>10.):
            self.recovery_start=None
            self.result=dict(state='blocked',reason='Recuo concluido; reavaliar rota',speed=0.)
            return
        if self.recovery_used and self.recovery_start is None:
            return
        if report['speed_mps']>.09 or abs(report['yaw_rate'])>.08:
            return
        if self.recovery_start is None and report['speed_mps']>.025:
            return
        points=np.asarray(report['points_local']).reshape(-1,3)
        envelopes=[dict(name=e['name'],low=np.asarray(e['low']),high=np.asarray(e['high'])) for e in report['envelopes']]
        if not envelopes:
            return
        result=rollout(points,np.asarray(report['com_m']),envelopes,'1',-.06,0.)
        if result is None:
            return
        if self.recovery_start is None:
            self.recovery_start=position
            self.recovery_used=True
            self.recovery_time=time.time()
        self.result=dict(state='reverse',reason='Recuo limitado a 35 cm em terreno observado',mode='1',speed=-.06,angle=0.,path=result[2])

    def status(self):
        return dict(self.result,enabled=self.enabled,goal=self.goal,timestamp=time.time(),
                    waypoint_index=self.waypoint_index,waypoint_count=len(self.waypoints))
