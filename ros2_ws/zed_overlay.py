"""Live ZED points in world coordinates, displayed only as a debug overlay."""
import time
import numpy as np
import json
from pathlib import Path

class ZedPointOverlay:
    def __init__(self, render_product):
        import omni.replicator.core as rep
        import omni.ui as ui
        from isaacsim.util.debug_draw import _debug_draw
        self.draw = _debug_draw.acquire_debug_draw_interface()
        import omni.usd
        from terrain_preview import TerrainPreview
        self.terrain = TerrainPreview(omni.usd.get_context().get_stage(), self.draw)
        from near_depth import NearDepth,FilteredCloud
        self.near=NearDepth(omni.usd.get_context().get_stage())
        self.product = render_product.path if hasattr(render_product,'path') else str(render_product)
        self.annotator = FilteredCloud(self.product)
        self.last = 0.
        self.nav_check=0.
        self.auto=False
        self.frames=0
        self.running=False
        self.near.set_enabled(False)
        self.window = ui.Window('ZED + profundidade proxima', width=480, height=210)
        with self.window.frame:
            with ui.VStack(spacing=8):
                with ui.HStack():
                    ui.Label('Mostrar pontos dos sensores')
                    self.enabled = ui.CheckBox().model
                    self.enabled.set_value(False)
                with ui.HStack():
                    ui.Label('Ativar sensores proximos em manual (mais pesado)')
                    self.manual_sensors=ui.CheckBox().model
                    self.manual_sensors.set_value(False)
                ui.Label('Azul = ZED + sensores de proximidade')
                self.status = ui.Label('A aguardar pontos...')
                ui.Label('Frente e tras: verde / amarelo / vermelho / cinzento')
                ui.Label('Previsao geometrica a baixa velocidade')
                self.terrain_status = ui.Label('A aguardar terreno...')
        self.enabled.add_value_changed_fn(lambda m: self.draw.clear_points() if not m.as_bool else None)

    def before_render(self):
        now=time.monotonic()
        if now-self.nav_check>.2:
            self.nav_check=now
            try:
                state=json.loads(Path('C:/isaacsim/ros2_ws/navigation_status.json').read_text())
                self.auto=state.get('enabled',False) and 0<=time.time()-state['timestamp']<2.
            except (OSError,ValueError,KeyError):
                self.auto=False
        wanted=self.auto or self.manual_sensors.as_bool
        if not wanted:
            if self.running:
                self.near.set_enabled(False);self.clear()
            self.running=False;self.frames=0
            self.status.text='Teleop leve: sensores proximos desligados'
            return
        self.running=True
        if self.frames==0 and now-self.last>=.25:
            self.near.set_enabled(True)
            self.frames=4

    def update(self):
        if not self.running or not self.frames:
            return
        self.frames-=1
        if self.frames:
            return
        self.near.set_enabled(False)
        self.last = time.monotonic()
        points = self.annotator.read()
        near_points,counts=self.near.read()
        self.draw.clear_points()
        if (points is None or not len(points)) and not len(near_points):
            self.terrain.clear()
            self.status.text = 'A aguardar pontos...'
            return
        # Replicator pointcloud returns world-space coordinates, including robot motion.
        points = np.asarray(points).reshape(-1, 3) if points is not None else np.empty((0,3))
        points = points[np.isfinite(points).all(axis=1)]
        counts['zed']=len(points)
        points=np.concatenate([points,near_points])
        self.terrain_status.text = self.terrain.update(points,counts)
        points = points[::max(1, int(np.ceil(len(points)/15000)))]
        count = len(points)
        if self.enabled.as_bool:
            self.draw.draw_points(points.tolist(), [(0., .85, 1., 1.)]*count, [3.]*count)
        self.status.text = f'{count} pontos mostrados; proximidade {sum(v>0 for k,v in counts.items() if k!="zed")}/{len(self.near.names)}'

    def clear(self):
        self.terrain.clear()
        self.draw.clear_points()

    def close(self):
        self.clear()
        self.annotator.close()
        self.near.close()
        self.window.destroy()

