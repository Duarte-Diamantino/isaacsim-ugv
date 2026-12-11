"""Local map browser. Run with the ROS Jazzy environment sourced."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs
import json
import os
import uuid
import subprocess
import sys
import base64
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from mission import validate_waypoints

ROOT = Path(__file__).resolve().parent
MAPS = ROOT.parent / 'slam_maps'
CACHE = {}

def map_path(value):
    path = (MAPS / value).resolve()
    if not path.is_relative_to(MAPS.resolve()) or path.suffix.lower() not in ('.db', '.mcap') or not path.is_file():
        raise ValueError('Mapa inexistente')
    return path

def preview(path):
    if os.name == 'nt':
        key = (str(path), path.stat().st_mtime_ns)
        if key not in CACHE:
            encoded = base64.b64encode(path.relative_to(MAPS).as_posix().encode()).decode()
            result = subprocess.run(['wsl.exe','-d','Ubuntu-24.04','--','bash','-lc',
                'source /opt/ros/jazzy/setup.bash; exec python3 /mnt/c/isaacsim/ros2_ws/dashboard/server.py --preview64 '+encoded], capture_output=True, text=True, timeout=90,
                creationflags=subprocess.CREATE_NO_WINDOW)
            if result.returncode:
                raise ValueError(result.stderr[-500:])
            CACHE[key] = json.loads(result.stdout)
        return CACHE[key]
    if path.suffix == '.db':
        matches = sorted(MAPS.rglob(path.stem + '_0.mcap'))
        if not matches and path.stem == 'forest_20261104_185135':
            matches = sorted(MAPS.rglob('replay_185135_0.mcap'))
        if not matches:
            return {'points': [], 'message': 'Mapa RTAB-Map guardado. Exporta para MCAP para visualizar aqui.'}
        path = matches[0]
    key = (str(path), path.stat().st_mtime_ns)
    if key in CACHE:
        return CACHE[key]
    import rosbag2_py
    import numpy as np
    from sensor_msgs.msg import PointCloud2
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/slam/cloud_map']))
    last = None
    while reader.has_next():
        _, data, _ = reader.read_next()
        last = data
    if last is None:
        raise ValueError('Este MCAP nao tem /slam/cloud_map')
    cloud = deserialize_message(last, PointCloud2)
    offsets = {f.name: f.offset for f in cloud.fields}
    if not all(name in offsets for name in ('x','y','z')):
        raise ValueError('Nuvem sem campos XYZ')
    dtype = np.dtype({'names':['x','y','z'], 'formats':[('>' if cloud.is_bigendian else '<')+'f4']*3,
                      'offsets':[offsets[n] for n in ('x','y','z')], 'itemsize':cloud.point_step})
    rows = np.ndarray((cloud.height,cloud.width), dtype=dtype, buffer=cloud.data, strides=(cloud.row_step,cloud.point_step))
    xyz = np.column_stack([rows[n].ravel() for n in ('x','y','z')])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    count = len(xyz)
    xyz = xyz[::max(1,int(np.ceil(count/20000)))]
    result = {'points': np.round(xyz,3).tolist(), 'count':count, 'frame':cloud.header.frame_id,
              'message':'Mapa guardado · vista de cima'}
    CACHE[key] = result
    return result

class Handler(BaseHTTPRequestHandler):
    def reply(self, value, status=200):
        data=json.dumps(value).encode()
        self.send_response(status)
        self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Content-Length',str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        request=urlparse(self.path)
        try:
            if request.path == '/api/navigation':
                try:
                    status=json.loads((ROOT.parent/'navigation_status.json').read_text())
                    status['online']=0<=time.time()-status['timestamp']<2.
                except (OSError,ValueError,KeyError):
                    status={'online':False,'state':'offline','reason':'Abre o teleop atualizado'}
                self.reply(status)
            elif request.path == '/api/maps':
                files = sorted((p for p in MAPS.rglob('*') if p.suffix in ('.db','.mcap')), reverse=True)
                self.reply([{'id':'usd_base','name':'Floresta USD · mapa base'}]+[{'id':str(p.relative_to(MAPS)), 'name':p.name, 'size':p.stat().st_size} for p in files])
            elif request.path == '/api/preview':
                selected=parse_qs(request.query).get('id',[''])[0]
                if selected == 'usd_base':
                    self.reply(json.loads((ROOT/'usd_top.json').read_text(encoding='utf-8')))
                else:
                    self.reply(preview(map_path(selected)))
            elif request.path == '/usd_top.png':
                data=(ROOT/'usd_top.png').read_bytes()
                self.send_response(200)
                self.send_header('Content-Type','image/png')
                self.send_header('Content-Length',str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif request.path == '/':
                data=(ROOT/'index.html').read_bytes()
                self.send_response(200)
                self.send_header('Content-Type','text/html; charset=utf-8')
                self.send_header('Content-Length',str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.reply({'error':'Pagina inexistente'},404)
        except Exception as error:
            self.reply({'error':str(error)},400)

    def do_POST(self):
        if urlparse(self.path).path == '/api/navigation':
            try:
                if urlparse(self.headers.get('Origin','')).netloc != self.headers.get('Host'):
                    raise ValueError('Origem invalida')
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<16384:
                    raise ValueError('Pedido invalido')
                command=json.loads(self.rfile.read(size))
                if command.get('mode') not in ('manual','auto'):
                    raise ValueError('Modo invalido')
                if command['mode']=='auto':
                    import math
                    if command.get('frame')!='World':
                        raise ValueError('A missao exige o referencial World do mapa USD')
                    validate_waypoints(command.get('waypoints'))
                    status=json.loads((ROOT.parent/'navigation_status.json').read_text())
                    if not 0<=time.time()-status['timestamp']<2.:
                        raise ValueError('Controlador desligado')
                command['timestamp']=time.time()
                temp=ROOT.parent/('navigation_command.'+uuid.uuid4().hex+'.tmp')
                temp.write_text(json.dumps(command))
                # WSL may briefly hold the mailbox open while polling it.
                deadline=time.monotonic()+1.
                while True:
                    try:
                        temp.replace(ROOT.parent/'navigation_command.json')
                        break
                    except PermissionError:
                        if time.monotonic()>=deadline:
                            temp.unlink(missing_ok=True)
                            raise
                        time.sleep(.02)
                self.reply({'accepted':True})
            except (OSError,ValueError,KeyError,TypeError) as error:
                self.reply({'error':str(error)},400)
            return
        if urlparse(self.path).path != '/api/import':
            self.reply({'error':'Pedido invalido'},404)
            return
        path = None
        try:
            origin=self.headers.get('Origin','')
            if origin and urlparse(origin).netloc != self.headers.get('Host'):
                raise ValueError('Origem invalida')
            name=Path(parse_qs(urlparse(self.path).query).get('name',[''])[0]).name
            if Path(name).suffix.lower() not in ('.db','.mcap'):
                raise ValueError('Escolhe um ficheiro .db ou .mcap')
            size=int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 512*1024*1024:
                raise ValueError('Limite de 512 MB por ficheiro')
            folder=MAPS/'importados'
            folder.mkdir(exist_ok=True)
            destination=folder/(uuid.uuid4().hex[:8]+'_'+name)
            path=destination.with_suffix('.upload')
            with path.open('xb') as output:
                remaining=size
                while remaining:
                    chunk=self.rfile.read(min(1024*1024,remaining))
                    if not chunk:
                        raise ValueError('Importacao interrompida')
                    output.write(chunk)
                    remaining-=len(chunk)
            os.replace(path,destination)
            self.reply({'id':str(destination.relative_to(MAPS))})
        except Exception as error:
            if path and path.exists():
                path.unlink()
            self.reply({'error':str(error)},400)

if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--preview64':
        sys.argv[1:]=['--preview',base64.b64decode(sys.argv[2]).decode()]
    if len(sys.argv) == 3 and sys.argv[1] == '--preview':
        print(json.dumps(preview(map_path(sys.argv[2]))))
    else:
        print('Painel UGV em http://localhost:8899',flush=True)
        ThreadingHTTPServer(('127.0.0.1',8899),Handler).serve_forever()

