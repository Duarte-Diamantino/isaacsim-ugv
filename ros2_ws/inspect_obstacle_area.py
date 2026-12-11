exec(open('assets/trees/make_sparse_forest.py').read().split('folder =')[0])
s=Usd.Stage.Open('assets/trees/forest_ugv_ros_fixed.usdc')
c=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
for path in ['/World/SquareTerrain','/World/LakeWater','/World/UGV','/World/ExtraTrees','/World/Forest']:
 p=s.GetPrimAtPath(path);print(path,c.ComputeWorldBound(p).ComputeAlignedRange())
p=s.GetPrimAtPath('/World/SquareTerrain');m=UsdGeom.Mesh(p)
print('terrain',len(m.GetPointsAttr().Get()),'faces',len(m.GetFaceVertexCountsAttr().Get()))
print('z limits',min(v[2] for v in m.GetPointsAttr().Get()),max(v[2] for v in m.GetPointsAttr().Get()))
print('transform',UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
for p in s.GetPrimAtPath('/World/ExtraTrees').GetChildren():
 b=c.ComputeWorldBound(p).ComputeAlignedRange();print(p.GetName(),b.GetMidpoint())
