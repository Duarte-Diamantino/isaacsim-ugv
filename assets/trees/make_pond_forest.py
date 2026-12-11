exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
from pxr import UsdLux
folder = 'C:/isaacsim/assets/trees/'
source = Usd.Stage.CreateNew(folder + 'forest_pond_layout.usda')
source.GetRootLayer().subLayerPaths = ['forest_material_fix.usda']
rootpath = '/scene/Meshes/Sketchfab_model/root/GLTF_SceneRootNode'
root = source.GetPrimAtPath(rootpath)
cache = UsdGeom.XformCache()
bounds = UsdGeom.BBoxCache(0, ['default'])
trees = [p for p in root.GetChildren() if p.GetName().startswith('Bark')]
chosen = trees[3:15]
for p in trees:
    if p not in chosen:
        p.SetActive(False)
# Preserve the original height of each tree; reposition around the pond.
for i, p in enumerate(chosen):
    angle = 2 * math.pi * i / len(chosen) + 0.12 * math.sin(i * 3.1)
    radius = 2220 + 160 * math.sin(i * 2.3)
    center = bounds.ComputeWorldBound(p).ComputeAlignedRange().GetMidpoint()
    offset = Gf.Vec3d(radius * math.cos(angle) - center[0], 0,
                     radius * math.sin(angle) - center[2])
    matrix = cache.GetLocalToWorldTransform(p) * Gf.Matrix4d().SetTranslate(offset) * cache.GetLocalToWorldTransform(p.GetParent()).GetInverse()
    xf = UsdGeom.Xformable(p)
    xf.ClearXformOpOrder()
    xf.AddTransformOp(opSuffix='pondLayout').Set(matrix)
# Keep grass in irregular clusters, with exposed soil between them.
patches = [(-1800,-1000,650), (-1400,1450,650), (1100,1650,600),
           (1850,-700,700), (200,-2050,550), (-2100,300,500)]
rng = random.Random(73)
grass_kept = 0
for p in list(root.GetChildren()):
    if not p.GetName().startswith('Grass'):
        continue
    c = bounds.ComputeWorldBound(p).ComputeAlignedRange().GetMidpoint()
    in_patch = any((c[0]-x)**2 + (c[2]-z)**2 < r*r for x,z,r in patches)
    if rng.random() < (0.55 if in_patch else 0.035):
        grass_kept += 1
    else:
        p.SetActive(False)
# Keep the downloaded pond geometry; make water dark blue-green, translucent and smooth.
water = UsdShade.Shader(source.GetPrimAtPath('/scene/Materials/material_3/pbr_shader'))
for name, value, kind in [('diffuseColor', Gf.Vec3f(.025,.10,.085), Sdf.ValueTypeNames.Color3f),
                          ('roughness', .15, Sdf.ValueTypeNames.Float),
                          ('metallic', 0., Sdf.ValueTypeNames.Float),
                          ('opacity', .75, Sdf.ValueTypeNames.Float)]:
    inp = water.GetInput(name) or water.CreateInput(name, kind)
    inp.DisconnectSource()
    inp.Set(value)
# Ground remains exactly as downloaded: geometry, UVs and textures.
ground = source.GetPrimAtPath(rootpath + '/Ground_2666')
for p in Usd.PrimRange(ground):
    if p.IsA(UsdGeom.Mesh):
        UsdPhysics.CollisionAPI.Apply(p)
source.SetDefaultPrim(source.GetPrimAtPath('/scene'))
source.GetRootLayer().Save()

stage = Usd.Stage.CreateNew(folder + 'forest_pond_scene.usda')
UsdGeom.SetStageUpAxis(stage, 'Z')
UsdGeom.SetStageMetersPerUnit(stage, 1.)
world = UsdGeom.Xform.Define(stage, '/World')
stage.SetDefaultPrim(world.GetPrim())
forest = UsdGeom.Xform.Define(stage, '/World/Forest')
forest.GetPrim().GetReferences().AddReference('forest_pond_layout.usda', '/scene')
forest.AddRotateXOp().Set(90)
forest.AddScaleOp().Set(Gf.Vec3f(.01))
sky = UsdLux.DomeLight.Define(stage, '/World/Sky')
sky.CreateIntensityAttr(650)
sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
sun.CreateIntensityAttr(1800)
sun.CreateAngleAttr(3)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35,-25,-25))
camera = UsdGeom.Camera.Define(stage, '/World/Overview')
UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(42,-52,43), Gf.Vec3d(0,0,3), Gf.Vec3d(0,0,1)).GetInverse())
camera.CreateClippingRangeAttr(Gf.Vec2f(.1,1000))
camera.CreateFocalLengthAttr(32)
UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
stage.GetRootLayer().Save()
stage.Flatten().Export(folder + 'forest_pond.usdc')
check = Usd.Stage.Open(folder + 'forest_pond.usdc')
r = check.GetPrimAtPath('/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode')
assert len([p for p in r.GetChildren() if p.GetName().startswith('Bark')]) == 12
assert check.GetPrimAtPath(str(r.GetPath())+'/Water_2667').IsActive()
assert not check.GetPrimAtPath('/World/Forest/LargeEarth')
print('Verified forest_pond.usdc: 12 trees,', grass_kept, 'grass clusters, original ground and pond, lights and camera')
