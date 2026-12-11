exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
s=Usd.Stage.Open('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
c=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
for p in Usd.PrimRange(s.GetPrimAtPath('/World/UGV')):
 if p.HasAPI(UsdPhysics.RigidBodyAPI):
  print(p.GetPath(), 'BOUND', c.ComputeWorldBound(p).ComputeAlignedRange(), 'TRANS', UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
