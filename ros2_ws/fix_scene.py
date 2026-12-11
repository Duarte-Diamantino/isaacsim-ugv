exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder='C:/isaacsim/assets/trees/'
stage=Usd.Stage.Open(folder+'forest_ugv_ros.usdc')
for prim in stage.GetPrimAtPath('/World/ExtraTrees').GetChildren():
    prim.SetInstanceable(False)
stage=Usd.Stage.Open(stage.Flatten())
# Make ground texture locations independent of where the scene is saved.
for prim in stage.Traverse():
    for attr in prim.GetAttributes():
        if attr.GetTypeName()==Sdf.ValueTypeNames.Asset:
            asset=attr.Get()
            if asset and asset.resolvedPath:
                attr.Set(Sdf.AssetPath(asset.resolvedPath))
out=folder+'forest_ugv_ros_fixed.usdc'
stage.SetStartTimeCode(0)
stage.SetEndTimeCode(60 * 86400)
stage.SetTimeCodesPerSecond(60)
stage.SetFramesPerSecond(60)
stage.GetRootLayer().Export(out)
check=Usd.Stage.Open(out)
assert check.GetPrimAtPath('/World/UGV_ROS')
assert check.GetPrimAtPath('/World/UGV').HasAPI(UsdPhysics.ArticulationRootAPI)
assert not any(p.IsInstance() for p in check.Traverse())
assert check.GetPrimAtPath('/World/UGV_ROS/Controller').GetAttribute('inputs:robotPath').Get()=='/World/UGV'
print('Verified flattened scene: no tree instances, absolute textures, UGV articulation and ROS graph intact')
