"""Seven simulated short-range depth cameras around wheels and antennas.

These are additional virtual sensors, not capabilities attributed to the ZED.
Geometry is rendered normally: occlusion and missing depth remain unknown.
"""
import numpy as np
import logging
from pxr import Gf, Usd, UsdGeom


class FilteredCloud:
    def __init__(self,product_path):
        import omni.replicator.core as rep
        self.path=product_path
        self.points=rep.AnnotatorRegistry.get_annotator('pointcloud',init_params={'includeUnlabelled':True})
        self.labels=rep.AnnotatorRegistry.get_annotator('semantic_segmentation')
        self.points.attach([self.path]);self.labels.attach([self.path])

    def read(self):
        data=self.points.get_data()
        if not isinstance(data,dict) or 'data' not in data:
            return np.empty((0,3))
        points=np.asarray(data['data']).reshape(-1,3)
        semantic=np.asarray(data.get('info',{}).get('pointSemantic',[])).reshape(-1)
        labels=self.labels.get_data()
        mapping=labels.get('info',{}).get('idToLabels',{}) if isinstance(labels,dict) else {}
        ids=[int(key) for key,value in mapping.items() if 'ugv_self' in str(value)]
        if len(semantic)!=len(points) or not mapping:
            return np.empty((0,3))
        return points[np.isfinite(points).all(axis=1)&~np.isin(semantic,ids)]

    def close(self):
        # Scene edits can invalidate SyntheticData nodes before detach runs.
        # Each annotator still gets its own cleanup attempt.
        for annotator in (self.labels,self.points):
            try:
                annotator.detach([self.path])
            except (TypeError,RuntimeError) as error:
                logging.getLogger(__name__).warning('Sensor cleanup %s: %s',self.path,error)


class NearDepth:
    def __init__(self,stage):
        import omni.replicator.core as rep
        self.products=[]
        self.annotators=[]
        self.names=[]
        with Usd.EditContext(stage,stage.GetSessionLayer()):
            from isaacsim.core.utils.semantics import add_update_semantics
            add_update_semantics(stage.GetPrimAtPath('/World/UGV'),'ugv_self',suffix='NearDepthSelf')
            for name,x,y,z in [('front_left',-.36,-.26,.08),('front_right',-.36,.26,.08),
                             ('rear_left',.36,-.26,.08),('rear_right',.36,.26,.08),
                             ('antenna_left',-.8,-.24,.065),('antenna_right',-.8,.24,.065),
                             ('underbody',0.,0.,.025)]:
                path='/World/UGV/base/NearDepth_'+name
                camera=UsdGeom.Camera.Define(stage,path)
                eye=Gf.Vec3d(x,y,z)
                target=Gf.Vec3d(x*.55,y*.45,-.03)
                up=Gf.Vec3d(0,1,0) if name=='underbody' else Gf.Vec3d(0,0,1)
                camera.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(eye,target,up).GetInverse())
                camera.CreateProjectionAttr('perspective')
                camera.CreateFocalLengthAttr(8.)
                camera.CreateHorizontalApertureAttr(24.)
                camera.CreateVerticalApertureAttr(24.)
                camera.CreateClippingRangeAttr(Gf.Vec2f(.02,3.))
                product=rep.create.render_product(path,(128,128))
                annotator=FilteredCloud(product.path)
                self.products.append(product)
                self.annotators.append(annotator)
                self.names.append(name)

    def set_enabled(self,enabled):
        for product in self.products:
            product.hydra_texture.set_updates_enabled(enabled)

    def read(self):
        clouds=[];counts={}
        for name,annotator in zip(self.names,self.annotators):
            points=annotator.read()
            counts[name]=len(points)
            if len(points):
                clouds.append(points)
        return (np.concatenate(clouds) if clouds else np.empty((0,3))),counts

    def close(self):
        for annotator,product in zip(self.annotators,self.products):
            annotator.close()
            product.destroy()
