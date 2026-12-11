"""Approximate hydrostatic buoyancy and quadratic drag; SI units, no fluid solver."""
import math
from pxr import Usd,UsdGeom,UsdPhysics,PhysicsSchemaTools,Gf
import carb
import omni.usd
import omni.physx
from omni.isaac.dynamic_control import _dynamic_control

def submerged_fraction(z,half_height,water_z):
    return max(0.,min(1.,(water_z-z+half_height)/(2*half_height)))

def point_force(volume,fraction,velocity,area,dt,mass):
    # Per-cell hydrostatic lift plus drag, capped to avoid explicit-step reversal.
    lift=1000.*9.81*volume*fraction
    drag=[]
    for v in velocity:
        value=-.5*1000.*1.1*area*fraction*abs(v)*v
        limit=mass*abs(v)/max(dt,1e-6)*.45
        drag.append(max(-limit,min(limit,value)))
    drag[2]+=lift
    return drag

class LakePhysics:
    def __init__(self,stage,extra_paths=(),effective_density=1500.):
        self.stage=stage
        lake=stage.GetPrimAtPath('/World/LakeWater')
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default'])
        bounds=cache.ComputeWorldBound(lake).ComputeAlignedRange()
        self.level=bounds.GetMidpoint()[2]
        self.radius=min(bounds.GetSize()[0],bounds.GetSize()[1])/2
        self.center=bounds.GetMidpoint()
        self.dc=_dynamic_control.acquire_dynamic_control_interface()
        self.api=omni.physx.get_physx_simulation_interface()
        self.stage_id=omni.usd.get_context().get_stage_id()
        self.bodies=[]
        for prim in stage.Traverse():
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):continue
            path=str(prim.GetPath())
            mass=UsdPhysics.MassAPI(prim).GetMassAttr().Get()
            if not mass or mass<=0:continue
            box=cache.ComputeRelativeBound(prim,prim).ComputeAlignedRange()
            size=box.GetSize();center=box.GetMidpoint()
            if min(size)<=0:continue
            explicit=prim.GetAttribute('water:displacedVolume')
            default_volume=mass/effective_density if path.startswith('/World/UGV/') else size[0]*size[1]*size[2]
            volume=explicit.Get() if explicit and explicit.HasAuthoredValueOpinion() else default_volume
            if volume<=0:continue
            # Eight distributed cells allow buoyancy/drag to produce roll and pitch torque.
            half=max(.005,size[2]/4)
            area=(size[0]*size[1]+size[0]*size[2]+size[1]*size[2])/3/8
            points=[Gf.Vec3d(center[0]+x*size[0]/4,center[1]+y*size[1]/4,center[2]+z*size[2]/4)
                    for x in (-1,1) for y in (-1,1) for z in (-1,1)]
            self.bodies.append(dict(path=path,handle=None,points=points,half=half,
                                    volume=volume/8,mass=mass/8,area=area,
                                    body_id=PhysicsSchemaTools.sdfPathToInt(prim.GetPath())))
        self.last_submerged=0
        print(f'Lake physics: {len(self.bodies)} bodies; level={self.level:.3f}m; effective density={effective_density}kg/m3',flush=True)

    def reset(self):
        for body in self.bodies:body['handle']=None

    def step(self,dt):
        submerged=0
        for body in self.bodies:
            handle=body['handle']
            if handle is None or handle==_dynamic_control.INVALID_HANDLE:
                handle=self.dc.get_rigid_body(body['path']);body['handle']=handle
            if handle==_dynamic_control.INVALID_HANDLE:continue
            pose=self.dc.get_rigid_body_pose(handle)
            origin=Gf.Vec3d(pose.p.x,pose.p.y,pose.p.z)
            if math.hypot(origin[0]-self.center[0],origin[1]-self.center[1])>self.radius+2:continue
            rotation=Gf.Rotation(Gf.Quatd(pose.r.w,Gf.Vec3d(pose.r.x,pose.r.y,pose.r.z)))
            velocity=self.dc.get_rigid_body_linear_velocity(handle)
            omega=self.dc.get_rigid_body_angular_velocity(handle)
            angular=Gf.Vec3d(omega.x,omega.y,omega.z)
            for local in body['points']:
                offset=rotation.TransformDir(local);point=origin+offset
                if math.hypot(point[0]-self.center[0],point[1]-self.center[1])>self.radius:continue
                # The land occludes the outer part of the water disk; no water on dry terrain.
                radius=math.hypot(point[0],point[1])
                terrain=-3.1+2.5*min(1.,max(0.,(radius-17.8)/4.5))
                if terrain>=self.level:continue
                fraction=submerged_fraction(point[2],body['half'],self.level)
                if not fraction:continue
                submerged+=1
                v=Gf.Vec3d(velocity.x,velocity.y,velocity.z)+Gf.Cross(angular,offset)
                force=point_force(body['volume'],fraction,v,body['area'],dt,body['mass'])
                self.api.apply_force_at_pos(self.stage_id,body['body_id'],carb.Float3(*force),carb.Float3(*point),'Force')
        self.last_submerged=submerged
