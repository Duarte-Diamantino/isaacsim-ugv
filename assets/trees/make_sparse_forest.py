import os
import sys
import math
import random

usd_lib = 'C:/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.wx64.r.cp311'
sys.path.insert(0, usd_lib)
dll_handle = os.add_dll_directory(usd_lib + '/bin')
from pxr import Usd, UsdGeom, UsdShade, UsdPhysics, Sdf, Gf

folder = 'C:/isaacsim/assets/trees/'
stage = Usd.Stage.CreateNew(folder + 'forest_sparse.usda')
stage.GetRootLayer().subLayerPaths = ['forest_material_fix.usda']
root = stage.GetPrimAtPath('/scene/Meshes/Sketchfab_model/root/GLTF_SceneRootNode')
keep = {'Bark_003_2675', 'Bark_006_2681', 'Bark_010_2689',
        'Bark_012_2693', 'Bark_014_2695', 'Bark_015_2697'}
rng = random.Random(42)
trees = grass = 0
for prim in list(root.GetChildren()):
    name = prim.GetName()
    if name.startswith('Bark'):
        if name not in keep:
            prim.SetActive(False)
        else:
            trees += 1
    elif name.startswith('Grass'):
        if rng.random() > 0.12:
            prim.SetActive(False)
        else:
            grass += 1
    elif name.startswith('Water'):
        prim.SetActive(False)

# Fill the former pond with a shallow earth surface, in world coordinates.
earth = UsdGeom.Mesh.Define(stage, '/scene/ClearingEarth')
segments = 96
points = [Gf.Vec3f(0, -150, 0)]
points += [Gf.Vec3f(1910 * math.cos(i * 2 * math.pi / segments), -150,
                   1910 * math.sin(i * 2 * math.pi / segments)) for i in range(segments)]
earth.CreatePointsAttr(points)
earth.CreateFaceVertexCountsAttr([3] * segments)
earth.CreateFaceVertexIndicesAttr([v for i in range(segments)
                                 for v in (0, 1 + (i + 1) % segments, 1 + i)])
earth.CreateSubdivisionSchemeAttr('none')
earth.CreateDoubleSidedAttr(True)
earth.CreateDisplayColorAttr([Gf.Vec3f(0.26, 0.18, 0.095)])
material = UsdShade.Material.Define(stage, '/scene/Materials/ClearingSoil')
shader = UsdShade.Shader.Define(stage, '/scene/Materials/ClearingSoil/Surface')
shader.CreateIdAttr('UsdPreviewSurface')
shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.26, 0.18, 0.095))
shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.95)
material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
UsdShade.MaterialBindingAPI.Apply(earth.GetPrim()).Bind(material)
UsdPhysics.CollisionAPI.Apply(earth.GetPrim())
stage.SetDefaultPrim(stage.GetPrimAtPath('/scene'))
stage.GetRootLayer().Save()
check = Usd.Stage.Open(folder + 'forest_sparse.usda')
meshes = [UsdGeom.Mesh(p) for p in check.Traverse() if p.IsA(UsdGeom.Mesh)]
triangles = sum(sum(max(0, n - 2) for n in (m.GetFaceVertexCountsAttr().Get() or [])) for m in meshes)
assert len([p for p in check.GetPrimAtPath(str(root.GetPath())).GetChildren() if p.GetName().startswith('Bark')]) == 6
assert check.GetPrimAtPath('/scene/ClearingEarth').HasAPI(UsdPhysics.CollisionAPI)
print(f'Saved forest_sparse.usda: {trees} trees, {grass} grass groups, {len(meshes)} meshes, {triangles} triangles')
