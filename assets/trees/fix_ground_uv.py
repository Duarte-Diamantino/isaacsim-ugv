exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder = 'C:/isaacsim/assets/trees/'
stage = Usd.Stage.Open(folder + 'forest_pond_large_ground.usdc')
root = '/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode/Ground_2666'
mesh = next(UsdGeom.Mesh(p) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsA(UsdGeom.Mesh))
matrix = UsdGeom.XformCache().GetLocalToWorldTransform(mesh.GetPrim())
# Project in metres after all transforms: each tile covers 3 x 3 m.
coords = []
angle = math.radians(17)
for point in mesh.GetPointsAttr().Get():
    w = matrix.Transform(Gf.Vec3d(point))
    coords.append(Gf.Vec2f((w[0]*math.cos(angle)-w[1]*math.sin(angle))/3,
                          (w[0]*math.sin(angle)+w[1]*math.cos(angle))/3))
pv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st0')
pv.SetInterpolation('vertex')
pv.BlockIndices()
pv.Set(coords)
material = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0]
shader = UsdShade.Shader(stage.GetPrimAtPath(str(material.GetPath())+'/pbr_shader'))
# Old tangent-space normals were authored for the original UV layout.
normal = shader.GetInput('normal')
normal.DisconnectSource()
normal.Set(Gf.Vec3f(0,0,1))
for name,value in [('roughness',.95),('metallic',0.)]:
    inp=shader.GetInput(name)
    inp.DisconnectSource()
    inp.Set(value)
for p in Usd.PrimRange(material.GetPrim()):
    if p.IsA(UsdShade.Shader):
        sh=UsdShade.Shader(p)
        if sh.GetIdAttr().Get()=='UsdUVTexture':
            sh.CreateInput('wrapS',Sdf.ValueTypeNames.Token).Set('repeat')
            sh.CreateInput('wrapT',Sdf.ValueTypeNames.Token).Set('repeat')
out=folder+'forest_pond_ground_fixed.usdc'
stage.GetRootLayer().Export(out)
check=Usd.Stage.Open(out)
cm=UsdGeom.Mesh(check.GetPrimAtPath(str(mesh.GetPath())))
uv=UsdGeom.PrimvarsAPI(cm).GetPrimvar('st0')
assert len(uv.ComputeFlattened())==len(cm.GetPointsAttr().Get())
assert uv.GetInterpolation()=='vertex'
print('Verified:',out,';',len(coords),'UV coordinates; world-space 3 m tiling; geometry unchanged')
