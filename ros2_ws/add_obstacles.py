"""Create a repeatable rock course on the east bank near the UGV spawn."""
exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
from pathlib import Path
import shutil

path = Path('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
backup = path.with_name('forest_ugv_ros_fixed.before_rocks.usdc')
if not backup.exists():
    shutil.copy2(path, backup)
stage = Usd.Stage.Open(str(path))
terrain = UsdGeom.Mesh(stage.GetPrimAtPath('/World/SquareTerrain'))
points = terrain.GetPointsAttr().Get()
# Terrain is a regular XY grid, with quads triangulated along the first diagonal.
xs = sorted(set(float(p[0]) for p in points))
ys = sorted(set(float(p[1]) for p in points))
heights = {(round(float(p[0]),5), round(float(p[1]),5)):float(p[2]) for p in points}
import bisect

def ground(x,y):
    i = max(0,min(len(xs)-2,bisect.bisect_right(xs,x)-1))
    j = max(0,min(len(ys)-2,bisect.bisect_right(ys,y)-1))
    x0,x1 = xs[i:i+2]
    y0,y1 = ys[j:j+2]
    u,v = (x-x0)/(x1-x0),(y-y0)/(y1-y0)
    z00 = heights[round(x0,5),round(y0,5)]
    z10 = heights[round(x1,5),round(y0,5)]
    z01 = heights[round(x0,5),round(y1,5)]
    z11 = heights[round(x1,5),round(y1,5)]
    if u >= v:
        return z00+(z10-z00)*u+(z11-z10)*v
    return z00+(z11-z01)*u+(z01-z00)*v

root = '/World/ObstacleCourse'
if stage.GetPrimAtPath(root):
    stage.RemovePrim(root)
UsdGeom.Xform.Define(stage,root)
rng = random.Random(102)
# x, y, length, width, exposed height (metres).
rocks = [(29.5,0,.35,.45,.02),(28,-1.2,.40,.45,.04),(29,-3,.50,.55,.06),
         (32,-3,.45,.5,.02),(34,-4,.55,.65,.04),(36,-5,.55,.65,.06),
         (30,-6,.7,.8,.15),(33,-7,1.,.85,.30),(36,-8,1.3,1.1,.50),
         (28,-8,.65,.8,.20),(30,-11,.9,1.1,.35),(34,-12,1.4,1.1,.5),
         (37,-11,.45,.6,.04),(38,-14,.5,.7,.06),
         (29,-14,1.2,.9,.4),(32,-15,.8,.8,.25)]
for number,(x,y,length,width,height) in enumerate(rocks,1):
    rock_path = root+f'/Rock_{number:02d}_{round(height*100):02d}cm'
    mesh = UsdGeom.Mesh.Define(stage,rock_path)
    vertices = []
    sectors = 9
    for ring in range(2):
        for k in range(sectors):
            angle = 2*math.pi*k/sectors
            factor = rng.uniform(.85,1.)*(1. if ring==0 else .62)
            dx,dy = math.cos(angle)*length*.5*factor,math.sin(angle)*width*.5*factor
            vertices.append(Gf.Vec3f(x+dx,y+dy,ground(x+dx,y+dy)+(-.015 if ring==0 else height*.65)))
    vertices.append(Gf.Vec3f(x,y,ground(x,y)+height))
    triangles = []
    for k in range(sectors):
        nxt = (k+1)%sectors
        triangles.extend([(k,nxt,sectors+nxt),(k,sectors+nxt,sectors+k),
                          (sectors+k,sectors+nxt,2*sectors)])
    for k in range(1,sectors-1):
        triangles.append((0,k+1,k))
    mesh.CreatePointsAttr(vertices)
    mesh.CreateFaceVertexCountsAttr([3]*len(triangles))
    mesh.CreateFaceVertexIndicesAttr([v for triangle in triangles for v in triangle])
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateExtentAttr(UsdGeom.PointBased(mesh).ComputeExtent(vertices))
    colors = [Gf.Vec3f(.31+t,.30+t,.27+t) for t in [rng.uniform(-.04,.08) for _ in triangles]]
    mesh.CreateDisplayColorAttr(colors)
    mesh.GetDisplayColorPrimvar().SetInterpolation('uniform')
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexHull')
    mesh.GetPrim().CreateAttribute('test:heightMeters',Sdf.ValueTypeNames.Float).Set(height)
    mesh.GetPrim().SetDocumentation(f'Rock with nominal exposed height {height*100:.0f} cm. Static convex collider.')
stage.GetRootLayer().Save()
check = Usd.Stage.Open(str(path))
children = check.GetPrimAtPath(root).GetChildren()
assert len(children)==len(rocks)
assert all(p.HasAPI(UsdPhysics.CollisionAPI) for p in children)
assert check.GetPrimAtPath('/World/UGV_ROS')
assert check.GetPrimAtPath('/World/UGV/base/ZED_Mount')
print(f'Saved {len(children)} rocks, heights 2-50 cm, east bank x=28..38, y=0..-15. Backup: {backup}')
