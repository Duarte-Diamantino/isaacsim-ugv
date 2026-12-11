exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder='C:/isaacsim/assets/trees/'
stage=Usd.Stage.Open(folder+'forest_pond_ground_fixed.usdc')
root='/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode/Ground_2666'
mesh=next(UsdGeom.Mesh(p) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsA(UsdGeom.Mesh))
material=UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0]
base=UsdShade.Shader(stage.GetPrimAtPath(str(material.GetPath())+'/tex_base'))
base.GetInput('file').Set(Sdf.AssetPath('sparse_grass_diff_4k.jpg'))
base.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
# Gentle continuous warping breaks the straight repeating rows of the old mapping.
matrix=UsdGeom.XformCache().GetLocalToWorldTransform(mesh.GetPrim())
coords=[]
for p in mesh.GetPointsAttr().Get():
    w=matrix.Transform(Gf.Vec3d(p)); x,y=w[0],w[1]
    u=(x+1.1*math.sin(y*.19)+.65*math.sin((x+y)*.13))/3.5
    v=(y+.9*math.sin(x*.16)+.55*math.cos((x-y)*.11))/3.5
    coords.append(Gf.Vec2f(u,v))
pv=UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st0'); pv.Set(coords)
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
out=folder+'forest_new_ground.usdc'
stage.GetRootLayer().Export(out)
check=Usd.Stage.Open(out)
asset=UsdShade.Shader(check.GetPrimAtPath(str(base.GetPath()))).GetInput('file').Get()
assert os.path.isfile(asset.resolvedPath)
assert len(coords)==len(mesh.GetPointsAttr().Get())
print('Verified downloaded texture resolves:',asset.resolvedPath)
print('Saved',out)
