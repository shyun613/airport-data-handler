"""Create a tiny synthetic bundle for browser and persistence checks only."""
import argparse
import json
from pathlib import Path
import struct
import zlib

try:
    from .geometry import project_world
except ImportError:
    from geometry import project_world


def png(path, width, height, rgb):
    def chunk(kind, payload):
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', zlib.crc32(kind+payload)&0xffffffff)
    rows = b''.join(b'\0' + bytes(rgb)*width for _ in range(height))
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
                           +chunk(b'IDAT', zlib.compress(rows))+chunk(b'IEND', b''))


def create(root):
    root = Path(root); root.mkdir(parents=True, exist_ok=True)
    (root/'map').mkdir(exist_ok=True); png(root/'map/map.png', 512, 512, [45, 70, 53])
    frames = []
    for i, t in enumerate([0., 1., 4., 100.]):
        image=root/f'frame{i}.png'; png(image, 640, 480, [45+i*10, 68, 105])
        frames.append({'id': f'f{i}', 'image': str(image.resolve()), 'image_size': [640,480],
                       'time_s': t, 'timestamp_ns': str(1700000000000000000+int(t*1e9)),
                       'source_frame_1based': i+1, 'pose': [37.46,126.45,90], 'projection_entry': None,
                       'original_entry': {'scene':'fixture','token':t,'pose':[37.46,126.45,0,0,0,0]}})
    (root/'scenes').mkdir(exist_ok=True); (root/'labels').mkdir(exist_ok=True)
    (root/'scenes/fixture.json').write_text(json.dumps(frames))
    labels={'schema_version':1,'scene_id':'fixture','revision':0,'next_plane_id':1,
            'id_block_intervals':{},'id_last_latlon':{},'frames':[{'id':f['id'],'points':[]} for f in frames], '_undo_history':[]}
    (root/'labels/fixture.json').write_text(json.dumps(labels))
    x,y=project_world(37.46,126.45)
    dataset={'schema_version':1,'asset_root':str(root.resolve()),'satellite':{'image':'map/map.png',
             'zoom':19,'bounds_world':[x-2000,y-2000,x+2000,y+2000],'tiles':[],'patches':[]},
             'scenes':[{'id':'fixture','name':'fixture','source':'test','camera':'front','frame_count':4,
                        'frames_file':'scenes/fixture.json','labels_file':'labels/fixture.json'}], 'front_tele_available':False}
    (root/'dataset.json').write_text(json.dumps(dataset)); return root


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--output',type=Path,required=True)
    print(create(p.parse_args().output))
