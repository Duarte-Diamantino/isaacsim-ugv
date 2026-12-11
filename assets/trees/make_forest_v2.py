exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder = 'C:/isaacsim/assets/trees/'
stage = Usd.Stage.CreateNew(folder + 'forest_v2.usda')
stage.GetRootLayer().subLayerPaths = ['forest_large.usda']
rootpath = '/scene/Meshes/Sketchfab_model/root/GLTF_SceneRootNode'
root = stage.GetPrimAtPath(rootpath)
stage.GetPrimAtPath(rootpath + '/Ground_2666').SetActive(False)
keep = {'Bark_003_2675', 'Bark_006_2681', 'Bark_010_2689',
        'Bark_012_2693', 'Bark_014_2695', 'Bark_015_2697',
        'Bark_002_2673', 'Bark_007_2683', 'Bark_008_2685',
        'Bark_011_2691', 'Bark_018_2703', 'Bark_020_2707'}
for prim in list(root.GetAllChildren()):
    if prim.GetName().startswith('Bark'):
        prim.SetActive(prim.GetName() in keep)

# Seat plants on the same surface, expanding the planted area horizontally.
cache = UsdGeom.XformCache()
bounds = UsdGeom.BBoxCache(0, ['default'])
for prim in list(root.GetChildren()):
    if not prim.GetName().startswith(('Bark', 'Grass')):
        continue
    box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
    center = box.GetMidpoint()
    delta = Gf.Vec3d(center[0] * 0.40, -160 - box.GetMin()[1], center[2] * 0.40)
    world = cache.GetLocalToWorldTransform(prim)
    parent = cache.GetLocalToWorldTransform(prim.GetParent())
    matrix = world * Gf.Matrix4d().SetTranslate(delta) * parent.GetInverse()
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTransformOp(opSuffix='groundPlacement').Set(matrix)

mesh = UsdGeom.Mesh(stage.GetPrimAtPath('/scene/LargeEarth'))
points = mesh.GetPointsAttr().Get()
UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st0').Set([Gf.Vec2f(p[0]/250, p[2]/250) for p in points])
# Matte earth: avoid the imported normal/roughness networks producing harsh highlights.
shader = UsdShade.Shader(stage.GetPrimAtPath('/scene/Materials/material/pbr_shader'))
for name, value, kind in [('roughness', 0.95, Sdf.ValueTypeNames.Float),
                          ('metallic', 0.0, Sdf.ValueTypeNames.Float),
                          ('normal', Gf.Vec3f(0, 0, 1), Sdf.ValueTypeNames.Normal3f)]:
    inp = shader.GetInput(name)
    if not inp:
        inp = shader.CreateInput(name, kind)
    inp.DisconnectSource()
    inp.Set(value)
stage.SetDefaultPrim(stage.GetPrimAtPath('/scene'))
stage.GetRootLayer().Save()
check = Usd.Stage.Open(folder + 'forest_v2.usda')
trees = [p for p in check.GetPrimAtPath(rootpath).GetChildren() if p.GetName().startswith('Bark')]
assert len(trees) == 12
assert not check.GetPrimAtPath(rootpath + '/Ground_2666').IsActive()
assert not check.GetPrimAtPath('/scene/ClearingEarth').IsActive()
meshes = [UsdGeom.Mesh(p) for p in check.Traverse() if p.IsA(UsdGeom.Mesh)]
print('Verified:', len(trees), 'trees;', len(meshes), 'meshes; one continuous ground, 2.5 m texture tiling')
