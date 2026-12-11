"""Third-person viewport camera attached to the moving chassis."""
from pxr import Gf, Usd, UsdGeom


def create_follow_camera(stage):
    chassis = stage.GetPrimAtPath('/World/UGV/base')
    if not chassis:
        raise ValueError('UGV chassis missing from the stage')
    path = chassis.GetPath().AppendChild('Seguir_UGV')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        camera = UsdGeom.Camera.Define(stage, path)
        # The UGV drives towards chassis -X. Look slightly ahead from behind.
        view = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(3.2, 0, 1.8), Gf.Vec3d(-0.5, 0, 0.35), Gf.Vec3d(0, 0, 1)
        )
        camera.MakeMatrixXform().Set(view.GetInverse())
        camera.CreateFocalLengthAttr(19.0)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500.0))
    return str(path)
