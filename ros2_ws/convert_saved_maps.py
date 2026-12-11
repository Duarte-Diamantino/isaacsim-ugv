from pathlib import Path
import subprocess, tempfile, sys
ws=Path('/mnt/c/isaacsim/ros2_ws')
root=ws/'slam_maps'
for db in sorted(root.glob('forest_*.db')):
    if db.stem=='forest_20261104_185135': continue
    dest=root/'Foxglove'/db.stem
    dest.parent.mkdir(exist_ok=True)
    if dest.exists(): continue
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['rtabmap-export','--opt','2','--poses_camera','--images_id','--output_dir',tmp,str(db)],check=True)
        subprocess.run([sys.executable,str(ws/'export_slam_replay.py'),tmp,str(dest)],check=True)
