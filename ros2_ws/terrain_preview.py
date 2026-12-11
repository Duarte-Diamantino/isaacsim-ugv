"""Draw short forward terrain assessments from the ZED point cloud."""
import json
import time
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, Gf
from omni.isaac.dynamic_control import _dynamic_control
from traversability import COLORS, evaluate
from state_io import write_snapshot
from point_memory import PointMemory

class TerrainPreview:
    def __init__(self, stage, draw):
        self.draw=draw
        self.dc=_dynamic_control.acquire_dynamic_control_interface()
        self.handle=None
        self.attachments=[]
        self.observations=PointMemory()
        bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        base=stage.GetPrimAtPath('/World/UGV/base')
        inverse=UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
        total=0.;weighted=np.zeros(3)
        for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/UGV')):
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            api=UsdPhysics.MassAPI(prim)
            mass=api.GetMassAttr().Get()
            center=api.GetCenterOfMassAttr().Get()
            if not mass or center is None or not np.isfinite(center).all():
                raise ValueError('Mass/COM missing for '+str(prim.GetPath()))
            matrix=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())*inverse
            if prim.GetName().startswith('gpr_'):
                box=bounds.ComputeRelativeBound(prim, prim).ComputeAlignedRange()
                self.attachments.append((str(prim.GetPath()), box))
            weighted+=mass*np.array(matrix.Transform(Gf.Vec3d(center)))
            total+=mass
        self.com=weighted/total
        # Forward and left for this vehicle correspond to chassis -X and -Y.
        self.com[:2]*=-1
        self.report=Path('C:/isaacsim/ros2_ws/terrain_preview.json')

    def update(self, points, sensor_counts=None):
        self.handle=self.dc.get_rigid_body('/World/UGV/base')
        if self.handle==_dynamic_control.INVALID_HANDLE:
            return 'A aguardar fisica'
        pose=self.dc.get_rigid_body_pose(self.handle)
        rotation=Gf.Rotation(Gf.Quatd(pose.r.w,Gf.Vec3d(pose.r.x,pose.r.y,pose.r.z)))
        forward=np.array(rotation.TransformDir(Gf.Vec3d(-1,0,0)))[:2]
        forward/=max(np.linalg.norm(forward),1e-9)
        left=np.array([-forward[1],forward[0]])
        basis=np.array([[forward[0],left[0],0.],[forward[1],left[1],0.],[0.,0.,1.]])
        origin=np.array([pose.p.x,pose.p.y,pose.p.z])
        envelopes=[]
        for path, box in self.attachments:
            handle=self.dc.get_rigid_body(path)
            if handle==_dynamic_control.INVALID_HANDLE:
                self.clear()
                return 'A aguardar pose das antenas'
            attachment=self.dc.get_rigid_body_pose(handle)
            orient=Gf.Rotation(Gf.Quatd(attachment.r.w,Gf.Vec3d(attachment.r.x,attachment.r.y,attachment.r.z)))
            position=np.array([attachment.p.x,attachment.p.y,attachment.p.z])
            corners=[]
            for x in (box.GetMin()[0],box.GetMax()[0]):
                for y in (box.GetMin()[1],box.GetMax()[1]):
                    for z in (box.GetMin()[2],box.GetMax()[2]):
                        corners.append((np.array(orient.TransformDir(Gf.Vec3d(x,y,z)))+position-origin)@basis)
            corners=np.asarray(corners)
            envelopes.append(dict(name=path.split('/')[-1],low=corners.min(axis=0),high=corners.max(axis=0)))
        now=time.time()
        # Short memory of actually seen terrain, to retain wheel support while
        # the forward-facing camera moves past it. Cleared when simulation stops.
        nearby=points[np.linalg.norm(points[:,:2]-origin[:2],axis=1)<6.]
        observed=self.observations.update(nearby,now)
        local=(observed-origin)@basis
        local=local[(np.abs(local[:,0])<5.)&(np.abs(local[:,1])<5.)]
        velocity=self.dc.get_rigid_body_linear_velocity(self.handle)
        speed=float(np.linalg.norm([velocity.x,velocity.y,velocity.z]))
        results=[evaluate(local,float(d),self.com,speed,envelopes) for d in np.arange(.6,4.,.15)]
        reverse=[evaluate(local,float(d),self.com,speed,envelopes) for d in -np.arange(.6,4.,.15)]
        for previous, current in zip(results, results[1:]):
            if previous['state'] != 'unknown' and current['state'] != 'unknown':
                difference = current['z'] - previous['z']
                if abs(difference) > .045:
                    current.update(state='red', reason='Queda ou degrau entre apoios')
        starts=[];ends=[];colors=[]
        for result in results + reverse:
            d=result['distance'];z=result['z']+.08
            for y in (-.20,0.,.20):
                starts.append(tuple(np.array([d-.06,y,z])@basis.T+origin))
                ends.append(tuple(np.array([d+.06,y,z])@basis.T+origin))
                colors.append(COLORS[result['state']])
        self.draw.clear_lines()
        self.draw.draw_lines(starts,ends,colors,[6.]*len(starts))
        first=next((r for r in results if r['state']!='green'),results[-1])
        report={'source':'ZED + near depth pointclouds','sensor_counts':sensor_counts or {},'model':'quasi_static_forward_preview',
                'timestamp':time.time(),'pose_world':[float(origin[0]),float(origin[1]),float(np.arctan2(forward[1],forward[0]))],
                'velocity_local':[float(np.dot([velocity.x,velocity.y],forward)),float(np.dot([velocity.x,velocity.y],left))],
                'yaw_rate':float(self.dc.get_rigid_body_angular_velocity(self.handle).z),
                'points_local':np.round(local,4).tolist(),
                'envelopes':[dict(name=e['name'],low=e['low'].tolist(),high=e['high'].tolist()) for e in envelopes],
                'com_m':self.com.tolist(),'speed_mps':speed,'samples':results,
                'reverse_samples':reverse,'antennas_included':True}
        if not write_snapshot(self.report,report):
            return 'Leitura local ativa; envio ao planeador temporariamente indisponivel'
        return f"{first['distance']:.1f} m: {first['reason']}"

    def clear(self):
        self.observations.clear()
        self.draw.clear_lines()
        self.handle=None
        write_snapshot(self.report,{'source':'ZED pointcloud','samples':[],
                                   'state':'unknown','reason':'Sem leitura ativa'})
