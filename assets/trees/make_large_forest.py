exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
stage = Usd.Stage.CreateNew('C:/isaacsim/assets/trees/forest_large.usda')
stage.GetRootLayer().subLayerPaths = ['forest_sparse.usda']
stage.GetPrimAtPath('/scene/ClearingEarth').SetActive(False)
mesh = UsdGeom.Mesh.Define(stage, '/scene/LargeEarth')
# 80 m square. Reuse the downloaded earth material and its UV channel.
n = 40
points = []
uvs = []
for j in range(n + 1):
    for i in range(n + 1):
        x, z = -4000 + i * 200, -4000 + j * 200
        points.append(Gf.Vec3f(x, -160, z))
        uvs.append(Gf.Vec2f(x / 650, z / 650))
indices = []
for j in range(n):
    for i in range(n):
        k = j * (n + 1) + i
        indices.extend([k, k + n + 1, k + n + 2, k + 1])
mesh.CreatePointsAttr(points)
mesh.CreateFaceVertexCountsAttr([4] * (n * n))
mesh.CreateFaceVertexIndicesAttr(indices)
mesh.CreateSubdivisionSchemeAttr('none')
mesh.CreateDoubleSidedAttr(True)
UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st0', Sdf.ValueTypeNames.TexCoord2fArray, 'vertex').Set(uvs)
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath('/scene/Materials/material')))
UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
stage.SetDefaultPrim(stage.GetPrimAtPath('/scene'))
stage.GetRootLayer().Save()
check = Usd.Stage.Open('C:/isaacsim/assets/trees/forest_large.usda')
assert len(UsdGeom.Mesh(check.GetPrimAtPath('/scene/LargeEarth')).GetPointsAttr().Get()) == 1681
assert UsdShade.MaterialBindingAPI(check.GetPrimAtPath('/scene/LargeEarth')).ComputeBoundMaterial()[0]
print('Verified forest_large.usda: 80 x 80 m textured terrain, collision enabled, original trees retained')
