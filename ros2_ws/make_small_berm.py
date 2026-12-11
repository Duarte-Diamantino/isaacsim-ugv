exec(open('assets/trees/make_sparse_forest.py').read().split('folder =')[0])
from pathlib import Path
import bisect,shutil
path=Path('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
backup=path.with_name('forest_ugv_ros_fixed.before_small_berm.usdc')
if not backup.exists():shutil.copy2(path,backup)
stage=Usd.Stage.Open(str(path))
old=stage.GetPrimAtPath('/World/ObstacleCourse')
if old:old.SetActive(False)
terrain=UsdGeom.Mesh(stage.GetPrimAtPath('/World/SquareTerrain'))
pts=terrain.GetPointsAttr().Get()
xs=sorted(set(float(p[0]) for p in pts));ys=sorted(set(float(p[1]) for p in pts))
zs={(float(p[0]),float(p[1])):float(p[2]) for p in pts}
def ground(x,y):
 i=min(len(xs)-2,max(0,bisect.bisect_right(xs,x)-1));j=min(len(ys)-2,max(0,bisect.bisect_right(ys,y)-1))
 x0,x1=xs[i:i+2];y0,y1=ys[j:j+2];u=(x-x0)/(x1-x0);v=(y-y0)/(y1-y0)
 if u>=v:return zs[x0,y0]+u*(zs[x1,y0]-zs[x0,y0])+v*(zs[x1,y1]-zs[x1,y0])
 return zs[x0,y0]+u*(zs[x1,y1]-zs[x0,y1])+v*(zs[x0,y1]-zs[x0,y0])
root='/World/SmallEarthBerm'
if stage.GetPrimAtPath(root):stage.RemovePrim(root)
mesh=UsdGeom.Mesh.Define(stage,root)
nx,ny=20,40
vertices=[];heights=[]
for j in range(ny+1):
 y=-1.25+2.5*j/ny
 for i in range(nx+1):
  x=28.5+i/nx
  h=.195*math.sin(math.pi*i/nx)*min(1,max(0,(1.25-abs(y))/.3))
  heights.append(h);vertices.append(Gf.Vec3f(x,y,ground(x,y)+h+.001))
indices=[]
for j in range(ny):
 for i in range(nx):
  k=j*(nx+1)+i;indices.extend([k,k+1,k+nx+2,k+nx+1])
mesh.CreatePointsAttr(vertices);mesh.CreateFaceVertexCountsAttr([4]*(nx*ny));mesh.CreateFaceVertexIndicesAttr(indices)
mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateExtentAttr(UsdGeom.PointBased(mesh).ComputeExtent(vertices))
UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'vertex').Set([Gf.Vec2f(p[0]/3.5,p[1]/3.5) for p in vertices])
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath('/World/TerrainMaterials/Type2')))
UsdPhysics.CollisionAPI.Apply(mesh.GetPrim());UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
mesh.GetPrim().SetDocumentation('Earth berm ahead of spawn: 2.5 m wide, 1 m long, maximum 0.196 m above terrain.')
assert max(heights)+.001<=.2
stage.GetRootLayer().Save()
check=Usd.Stage.Open(str(path));assert check.GetPrimAtPath(root).HasAPI(UsdPhysics.CollisionAPI)
assert not check.GetPrimAtPath('/World/ObstacleCourse').IsActive()
print('Original forest restored; earth berm 19.6 cm high at x=29, y=0; previous rock course disabled.')
