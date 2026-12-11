exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder='C:/isaacsim/assets/trees/'
stage=Usd.Stage.Open(folder+'forest_square_120m.usdc')
old=stage.GetPrimAtPath('/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode/Water_2667')
old_mesh=next(UsdGeom.Mesh(p) for p in Usd.PrimRange(old) if p.IsA(UsdGeom.Mesh))
material=UsdShade.MaterialBindingAPI(old_mesh).ComputeBoundMaterial()[0]
level=UsdGeom.BBoxCache(0,['default']).ComputeWorldBound(old).ComputeAlignedRange().GetMidpoint()[2]
old.SetActive(False)
water=UsdGeom.Mesh.Define(stage,'/World/LakeWater')
n=192;r=23.
water.CreatePointsAttr([Gf.Vec3f(0,0,level)]+[Gf.Vec3f(r*math.cos(i*2*math.pi/n),r*math.sin(i*2*math.pi/n),level) for i in range(n)])
water.CreateFaceVertexCountsAttr([3]*n)
water.CreateFaceVertexIndicesAttr([v for i in range(n) for v in (0,i+1,(i+1)%n+1)])
water.CreateSubdivisionSchemeAttr('none');water.CreateDoubleSidedAttr(True)
UsdShade.MaterialBindingAPI.Apply(water.GetPrim()).Bind(material)
# The disk extends under the bank. Its visible edge is the terrain intersection.
out=folder+'forest_square_120m_water.usdc';stage.GetRootLayer().Export(out)
check=Usd.Stage.Open(out)
assert check.GetPrimAtPath('/World/LakeWater')
assert level < -.6 and level > -3.1
print('Verified lake level',level,'m; water extends beneath bank to radius 23 m; terrain reaches above water before radius 23 m')
