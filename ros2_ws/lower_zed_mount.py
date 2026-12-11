exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
p='C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc'
s=Usd.Stage.Open(p)
r='/World/UGV/base/ZED_Mount'
source=s.GetPrimAtPath('/World/UGV/base/visuals/gpr_arm_r1')
cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
b=cache.ComputeWorldBound(source).ComputeAlignedRange();center=b.GetMidpoint()
for name in ['PostLeft','PostRight','NewCrossbar']:
 s.RemovePrim(r+'/'+name)
dest=r+'/gpr_arm_r1_front'
Sdf.CopySpec(s.GetRootLayer(),source.GetPath(),s.GetRootLayer(),Sdf.Path(dest))
# Reuse the actual aluminium profile across the ends of the existing arms.
m=UsdGeom.Xformable(source).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
m=m*Gf.Matrix4d().SetTranslate(-center)*Gf.Matrix4d().SetScale(Gf.Vec3d(.4494/(b.GetMax()[0]-b.GetMin()[0]),1,1))*Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),90))*Gf.Matrix4d().SetTranslate(Gf.Vec3d(-.83,0,.46))
x=UsdGeom.Xformable(s.GetPrimAtPath(dest));x.ClearXformOpOrder();x.AddTransformOp().Set(m)
for name in ['CameraBracket','ZED_Housing','LensLeft','LensRight','CameraLeft','CameraRight']:
 a=s.GetPrimAtPath(r+'/'+name).GetAttribute('xformOp:translate');v=a.Get();a.Set(v+Gf.Vec3d(-.15,0,-.35))
s.GetPrimAtPath(r).SetDocumentation('Front crossbar copied from gpr_arm_r1, at the same height, spanning the existing arms. Stereo camera mounted centrally.')
s.GetRootLayer().Save()
c=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
new=c.ComputeWorldBound(s.GetPrimAtPath(dest)).ComputeAlignedRange()
assert abs(new.GetMidpoint()[2]-center[2])<1e-6
assert not s.GetPrimAtPath(r+'/PostLeft')
print('Saved; original arm height:',center[2],'new crossbar:',new)
