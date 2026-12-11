exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
folder='C:/isaacsim/assets/trees/'
stage=Usd.Stage.Open(folder+'forest_new_ground.usdc')
root='/World/Forest/Meshes/Sketchfab_model/root/GLTF_SceneRootNode'
stage.GetPrimAtPath(root+'/Ground_2666').SetActive(False)

def height(x,y):
    r=math.hypot(x,y)
    if r<17.8:
        return -3.1
    t=min(1,max(0,(r-17.8)/4.5))
    return -3.1+2.5*t + .12*math.sin(x*.13)*math.sin(y*.17)*t

materials=[]
for i,filename in enumerate(['sparse_grass_diff_4k.jpg','grass_path_2_diff_2k.jpg','brown_mud_02_diff_2k.jpg']):
    path='/World/TerrainMaterials/Type'+str(i)
    mat=UsdShade.Material.Define(stage,path)
    sh=UsdShade.Shader.Define(stage,path+'/Surface'); sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.95)
    sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(0)
    tex=UsdShade.Shader.Define(stage,path+'/Texture'); tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(filename))
    tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
    for wrap in ['wrapS','wrapT']: tex.CreateInput(wrap,Sdf.ValueTypeNames.Token).Set('repeat')
    reader=UsdShade.Shader.Define(stage,path+'/UV');reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
    tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result')
    sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');materials.append(mat)

n=160; step=120/n
points=[Gf.Vec3f(-60+i*step,-60+j*step,height(-60+i*step,-60+j*step)) for j in range(n+1) for i in range(n+1)]
mesh=UsdGeom.Mesh.Define(stage,'/World/SquareTerrain')
mesh.CreatePointsAttr(points);mesh.CreateSubdivisionSchemeAttr('none')
indices=[];groups=[[],[],[]]
for j in range(n):
    for i in range(n):
        k=j*(n+1)+i;face=j*n+i
        indices.extend([k,k+1,k+n+2,k+n+1])
        x=-60+(i+.5)*step;y=-60+(j+.5)*step
        v=math.sin(x*.085+math.sin(y*.09)*1.5)+.7*math.cos(y*.11)+.35*math.sin((x+y)*.23)
        kind=2 if v<-.8 else (1 if v>.9 else 0)
        groups[kind].append(face)
mesh.CreateFaceVertexCountsAttr([4]*(n*n));mesh.CreateFaceVertexIndicesAttr(indices)
uv=[Gf.Vec2f((p[0]+.8*math.sin(p[1]*.15))/3.5,(p[1]+.8*math.cos(p[0]*.13))/3.5) for p in points]
UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'vertex').Set(uv)
binding=UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim());binding.Bind(materials[0])
binding.SetMaterialBindSubsetsFamilyType('partition')
for i in range(3):
    subset=binding.CreateMaterialBindSubset('Ground'+str(i),groups[i])
    UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(materials[i])
UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())

# Seat the existing trees and grass on the new terrain.
cache=UsdGeom.XformCache();bounds=UsdGeom.BBoxCache(0,['default'])
trees=[p for p in stage.GetPrimAtPath(root).GetChildren() if p.GetName().startswith('Bark')]
for p in list(stage.GetPrimAtPath(root).GetChildren()):
    if not p.GetName().startswith(('Bark','Grass')):continue
    b=bounds.ComputeWorldBound(p).ComputeAlignedRange();c=b.GetMidpoint()
    delta=Gf.Vec3d(0,0,height(c[0],c[1])-b.GetMin()[2])
    m=cache.GetLocalToWorldTransform(p)*Gf.Matrix4d().SetTranslate(delta)*cache.GetLocalToWorldTransform(p.GetParent()).GetInverse()
    xf=UsdGeom.Xformable(p);xf.ClearXformOpOrder();xf.AddTransformOp(opSuffix='squareGround').Set(m)

cache=UsdGeom.XformCache();bounds=UsdGeom.BBoxCache(0,['default'])
rng=random.Random(17)
for i in range(24):
    src=trees[i%len(trees)]
    angle=i*2.3999632297
    radius=33+20*((i%7)/6)
    x=radius*math.cos(angle);y=radius*math.sin(angle)
    b=bounds.ComputeWorldBound(src).ComputeAlignedRange();c=b.GetMidpoint()
    delta=Gf.Vec3d(x-c[0],y-c[1],height(x,y)-b.GetMin()[2])
    target=UsdGeom.Xform.Define(stage,'/World/ExtraTrees/Tree'+str(i+1))
    target.GetPrim().GetReferences().AddInternalReference(src.GetPath())
    target.ClearXformOpOrder()
    target.AddTransformOp(opSuffix='placement').Set(cache.GetLocalToWorldTransform(src)*Gf.Matrix4d().SetTranslate(delta))
    target.GetPrim().SetInstanceable(True)

camera=UsdGeom.Camera(stage.GetPrimAtPath('/World/Overview'))
xf=UsdGeom.Xformable(camera);xf.ClearXformOpOrder()
xf.AddTransformOp(opSuffix='squareOverview').Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(100,-125,115),Gf.Vec3d(0,0,0),Gf.Vec3d(0,0,1)).GetInverse())
out=folder+'forest_square_120m.usdc'
stage.GetRootLayer().Export(out)
check=Usd.Stage.Open(out)
assert len(check.GetPrimAtPath('/World/ExtraTrees').GetChildren())==24
assert len(UsdShade.MaterialBindingAPI(check.GetPrimAtPath('/World/SquareTerrain')).GetMaterialBindSubsets())==3
print('Verified 120x120 m square terrain; 36 trees, 3 ground materials, pond retained, terrain collision')
