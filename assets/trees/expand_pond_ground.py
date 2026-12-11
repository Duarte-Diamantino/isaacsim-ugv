exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder = 'C:/isaacsim/assets/trees/'
stage = Usd.Stage.Open(folder + 'forest_pond.usdc')
root = '/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode/Ground_2666'
mesh = next(UsdGeom.Mesh(p) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsA(UsdGeom.Mesh))
cache = UsdGeom.XformCache()
matrix = cache.GetLocalToWorldTransform(mesh.GetPrim())
inverse = matrix.GetInverse()
points = mesh.GetPointsAttr().Get()
new_points = []
changed = 0
for p in points:
    w = matrix.Transform(Gf.Vec3d(p))
    radius = math.hypot(w[0], w[1])
    # Keep the shore fixed; expand the outer soil to approximately 90 m across.
    if radius > 18.9:
        new_radius = 18.9 + (radius - 18.9) * 3.8
        w[0] *= new_radius / radius
        w[1] *= new_radius / radius
        changed += 1
    new_points.append(Gf.Vec3f(inverse.Transform(w)))
mesh.GetPointsAttr().Set(new_points)
mesh.GetExtentAttr().Clear()
# Preserve original UVs, ground material and every vegetation/water transform.
stage.GetRootLayer().Export(folder + 'forest_pond_large_ground.usdc')
check = Usd.Stage.Open(folder + 'forest_pond_large_ground.usdc')
ground = check.GetPrimAtPath(root)
box = UsdGeom.BBoxCache(0,['default']).ComputeWorldBound(ground).ComputeAlignedRange()
size = box.GetSize()
assert changed > 0
assert size[0] > 80 and size[1] > 80
print('Verified expanded soil:', tuple(round(x,1) for x in size), 'metres;',changed,'vertices expanded; original shore and UVs preserved')
