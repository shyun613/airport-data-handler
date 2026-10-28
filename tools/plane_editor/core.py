"""Atomic plane labels, explicit propagation, and legacy-compatible exports."""
import copy
import json
import math
import os
from pathlib import Path
import tempfile
import threading

try:
    from .geometry import camera_projection, camera_fov, finite, interpolate, project_world
except ImportError:
    from geometry import camera_projection, camera_fov, finite, interpolate, project_world


class EditorError(Exception):
    def __init__(self, message, status=400):
        super().__init__(message); self.status = status


def safe_path(root, relative):
    if not isinstance(relative, str) or not relative or '\x00' in relative:
        raise EditorError('Invalid path', 403)
    rel = Path(relative); root = Path(root).resolve()
    if rel.is_absolute() or '..' in rel.parts: raise EditorError('Path escapes root', 403)
    path = (root/rel).resolve()
    if not path.is_relative_to(root): raise EditorError('Path escapes root', 403)
    return path


def read_json(path):
    try: return json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError as exc: raise EditorError('File not found', 404) from exc
    except (OSError, ValueError) as exc: raise EditorError('Cannot read annotation file', 500) from exc


def atomic_json(path, document):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True); temporary = None
    try:
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=path.parent, prefix='.plane-', suffix='.tmp', delete=False) as stream:
            temporary = stream.name
            json.dump(document, stream, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
            stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, path); temporary = None
        if hasattr(os, 'O_DIRECTORY'):
            descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try: os.fsync(descriptor)
            finally: os.close(descriptor)
    finally:
        if temporary:
            try: os.unlink(temporary)
            except FileNotFoundError: pass


def validate_latlon(lat, lon):
    if not finite(lat) or not finite(lon) or not -85.05112878 <= lat <= 85.05112878 or not -180 <= lon <= 180:
        raise EditorError('A finite WGS84 point is required')
    return float(lat), float(lon)


def blocked(document, plane_id, index):
    return any(start <= index and (end is None or index < end)
               for start, end in document['id_block_intervals'].get(str(plane_id), []))


class PlaneStore:
    def __init__(self, data_dir, read_only=False):
        self.root = Path(data_dir).resolve(); self.dataset = read_json(self.root/'dataset.json')
        self.asset_root = Path(self.dataset['asset_root']).resolve()
        self.scenes = {scene['id']: scene for scene in self.dataset['scenes']}
        if len(self.scenes) != len(self.dataset['scenes']): raise EditorError('Duplicate scene IDs', 500)
        self.lock = threading.RLock(); self.read_only = read_only; self.client_modes = {}
        satellite = self.dataset['satellite']; paths = [satellite['image']]
        paths += [tile['image'] for tile in satellite.get('tiles', [])]
        paths += [patch['image'] for patch in satellite.get('patches', []) if patch.get('image')]
        self.assets = {name: safe_path(self.asset_root, name) for name in paths}

    def _load(self, scene_id):
        if scene_id not in self.scenes: raise EditorError('Unknown scene', 404)
        scene = self.scenes[scene_id]; frames = read_json(safe_path(self.root, scene['frames_file']))
        document = read_json(safe_path(self.root, scene['labels_file']))
        if document.get('schema_version') != 1 or document.get('scene_id') != scene_id:
            raise EditorError('Invalid labels schema', 500)
        if [f['id'] for f in frames] != [f['id'] for f in document['frames']]:
            raise EditorError('Label frame identity/order mismatch', 500)
        if len({f['id'] for f in frames}) != len(frames): raise EditorError('Duplicate frames', 500)
        return scene, frames, document

    def get_dataset(self):
        value = copy.deepcopy(self.dataset); value.pop('asset_root', None)
        with self.lock:
            for scene in value['scenes']:
                document = read_json(safe_path(self.root, scene['labels_file']))
                scene['annotated_frames'] = sum(bool(row['points']) for row in document['frames'])
        value['read_only'] = self.read_only; return value

    def _public(self, frames, document):
        result = copy.deepcopy({key: value for key, value in document.items() if key != '_undo_history'})
        for frame, row in zip(frames, result['frames']):
            for point in row['points']:
                uv = point.get('pixel_override')
                if uv is None: uv = camera_projection([point['lat'], point['lon']], frame.get('projection_entry'))
                point['pixel'] = uv
        return result

    def get_scene(self, scene_id):
        with self.lock:
            scene, frames, document = self._load(scene_id)
            public_frames = [{k: v for k, v in frame.items() if k not in ('original_entry', 'projection_entry')}
                             for frame in frames]
            for frame, source in zip(public_frames, frames):
                entry = source.get('projection_entry')
                frame['fov'] = camera_fov(entry, source['image_size'])
                frame['calibration_available'] = bool(entry and entry.get('intrinsics') and entry.get('extrinsics')
                                                      and entry.get('projection_available', True))
            return {'scene': copy.deepcopy(scene), 'frames': public_frames,
                    'labels': self._public(frames, document), 'read_only': self.read_only}

    def media_path(self, scene_id, frame_id):
        scene, frames, _ = self._load(scene_id)
        for frame in frames:
            if frame['id'] == frame_id: return Path(frame['image'])
        raise EditorError('Unknown frame', 404)

    def asset_path(self, relative):
        if relative not in self.assets: raise EditorError('Unregistered map asset', 404)
        return self.assets[relative]

    def set_mode(self, client_id, read_only):
        if not isinstance(client_id, str) or not 8 <= len(client_id) <= 128 or type(read_only) is not bool:
            raise EditorError('Invalid client mode')
        with self.lock:
            if client_id not in self.client_modes and len(self.client_modes) >= 2000:
                raise EditorError('Too many editor sessions', 429)
            self.client_modes[client_id] = read_only
        return {'read_only': self.read_only or read_only}

    @staticmethod
    def _snapshot(document):
        return copy.deepcopy({key: value for key, value in document.items() if key not in ('_undo_history', 'revision')})

    def mutate(self, operation, payload):
        with self.lock:
            client_id = payload.get('client_id')
            if not isinstance(client_id, str) or not 8 <= len(client_id) <= 128:
                raise EditorError('A client session ID is required')
            if self.read_only or self.client_modes.get(client_id, False): raise EditorError('Read-only mode', 403)
            scene, frames, document = self._load(payload.get('scene_id'))
            if type(payload.get('revision')) is not int or payload['revision'] != document['revision']:
                raise EditorError('Labels changed in another tab. Reload the scene.', 409)
            before = self._snapshot(document); frame_ids = [f['id'] for f in frames]
            frame_id = payload.get('frame_id')
            if frame_id not in frame_ids: raise EditorError('Unknown frame', 404)
            index = frame_ids.index(frame_id); row = document['frames'][index]
            if operation == 'undo':
                history = document.get('_undo_history', [])
                if not history: raise EditorError('No operation to undo')
                snapshot = history.pop(); revision = document['revision']
                document = copy.deepcopy(snapshot); document.update(revision=revision+1, _undo_history=history)
                atomic_json(safe_path(self.root, scene['labels_file']), document)
                return {'labels': self._public(frames, document)}
            if operation == 'point': self._point(frames, document, index, payload)
            elif operation == 'delete': self._delete(document, index, payload)
            elif operation == 'carry': self._carry(frames, document, index, payload, frame_ids)
            elif operation == 'interpolate': self._interpolate(frames, document, index, payload)
            else: raise EditorError('Unknown operation', 404)
            if self._snapshot(document) != before:
                document.setdefault('_undo_history', []).append(before)
                document['_undo_history'] = document['_undo_history'][-20:]
                document['revision'] += 1
                atomic_json(safe_path(self.root, scene['labels_file']), document)
            return {'labels': self._public(frames, document)}

    def _point(self, frames, document, index, payload):
        row = document['frames'][index]; plane_id = payload.get('plane_id'); creating = plane_id is None
        if plane_id is None:
            plane_id = document['next_plane_id']; document['next_plane_id'] += 1
        if type(plane_id) is not int or plane_id < 0: raise EditorError('Invalid plane ID')
        point = next((p for p in row['points'] if p['id'] == plane_id), None)
        if point is None:
            if not creating and not payload.get('reuse'):
                raise EditorError('Use explicit ID reuse to restore an existing aircraft')
            if blocked(document, plane_id, index) and not payload.get('reuse'):
                raise EditorError('This aircraft ID is blocked; explicitly reuse the ID')
            document['next_plane_id'] = max(document['next_plane_id'], plane_id+1)
            point = {'id': plane_id}; row['points'].append(point)
        if payload.get('reuse'):
            intervals = document['id_block_intervals'].get(str(plane_id), [])
            document['id_block_intervals'][str(plane_id)] = [([a, index] if a < index and (b is None or index < b) else [a, b])
                                                           for a, b in intervals if not (a == index and (b is None or index < b))]
        if 'pixel_override' in payload and 'lat' not in payload:
            if 'lat' not in point: raise EditorError('Place the aircraft on the map first')
            uv = payload['pixel_override']; width, height = frames[index]['image_size']
            if uv is not None and (not isinstance(uv, list) or len(uv) != 2
                    or not all(finite(v) for v in uv) or not 0 <= uv[0] < width or not 0 <= uv[1] < height):
                raise EditorError('Pixel must be within the original image')
            point['pixel_override'] = [float(v) for v in uv] if uv else None
        else:
            lat, lon = validate_latlon(payload.get('lat'), payload.get('lon'))
            point.update(lat=lat, lon=lon, pixel_override=None, manual_keyframe=True, source='manual')
            document['id_last_latlon'][str(plane_id)] = [lat, lon]

    @staticmethod
    def _delete(document, index, payload):
        plane_id = payload.get('plane_id'); scope = payload.get('scope', 'forward')
        if type(plane_id) is not int or scope not in ('forward', 'current'): raise EditorError('Invalid deletion')
        current = next((p for p in document['frames'][index]['points'] if p['id'] == plane_id), None)
        if current is None: raise EditorError('Aircraft ID not present in this frame')
        document['id_last_latlon'][str(plane_id)] = [current['lat'], current['lon']]
        end = None if scope == 'forward' else index+1
        document['id_block_intervals'].setdefault(str(plane_id), []).append([index, end])
        for row in document['frames'][index:None if end is None else end]:
            row['points'] = [p for p in row['points'] if p['id'] != plane_id]

    @staticmethod
    def _carry(frames, document, index, payload, frame_ids):
        target = payload.get('target_frame_id')
        if target not in frame_ids: raise EditorError('Unknown target frame')
        end = frame_ids.index(target)
        if end <= index: return
        size = payload.get('view_size_world')
        if size is not None and (not isinstance(size, list) or len(size) != 2
                                or not all(finite(v) and v > 0 for v in size)):
            raise EditorError('Invalid map viewport')
        for i in range(index+1, end+1):
            if frames[i]['time_s']-frames[i-1]['time_s'] > 60: continue
            present = {p['id'] for p in document['frames'][i]['points']}
            center = project_world(*frames[i]['pose'][:2])
            for point in document['frames'][i-1]['points']:
                if point['id'] in present or blocked(document, point['id'], i): continue
                if size:
                    world = project_world(point['lat'], point['lon'])
                    if abs(world[0]-center[0]) > size[0]/2 or abs(world[1]-center[1]) > size[1]/2: continue
                copy_point = copy.deepcopy(point)
                copy_point.update(pixel_override=None, manual_keyframe=False, source='carried')
                document['frames'][i]['points'].append(copy_point)

    @staticmethod
    def _interpolate(frames, document, index, payload):
        plane_id = payload.get('plane_id')
        if type(plane_id) is not int: raise EditorError('Select an aircraft ID first')
        keys = [i for i, row in enumerate(document['frames'])
                if any(p['id'] == plane_id and p.get('manual_keyframe') for p in row['points'])]
        if len(keys) < 2: raise EditorError('At least two manual points for this ID are required')
        for a, b in zip(keys, keys[1:]):
            if not a <= index <= b and not payload.get('all'): continue
            if any(frames[j]['time_s']-frames[j-1]['time_s'] > 60 for j in range(a+1, b+1)): continue
            start = next(p for p in document['frames'][a]['points'] if p['id'] == plane_id)
            end = next(p for p in document['frames'][b]['points'] if p['id'] == plane_id)
            span = frames[b]['time_s']-frames[a]['time_s']
            if span <= 0: continue
            for i in range(a+1, b):
                if blocked(document, plane_id, i): continue
                ratio = (frames[i]['time_s']-frames[a]['time_s'])/span
                lat, lon = interpolate([start['lat'], start['lon']], [end['lat'], end['lon']], ratio)
                point = next((p for p in document['frames'][i]['points'] if p['id'] == plane_id), None)
                if point is None:
                    point = {'id': plane_id}; document['frames'][i]['points'].append(point)
                point.update(lat=lat, lon=lon, pixel_override=None, manual_keyframe=False, source='interpolated')

    def export(self, scene_id, kind):
        with self.lock:
            scene, frames, document = self._load(scene_id)
            if kind == 'state':
                keys = {}
                for i, row in enumerate(document['frames']):
                    for point in row['points']:
                        if point.get('manual_keyframe'): keys.setdefault(str(point['id']), []).append(i)
                return {'next_plane_id': document['next_plane_id'],
                        'id_block_intervals': copy.deepcopy(document['id_block_intervals']),
                        'id_last_latlon': copy.deepcopy(document['id_last_latlon']),
                        'frame_point_ids': {str(i): [p['id'] for p in row['points']] for i, row in enumerate(document['frames']) if row['points']},
                        'id_manual_keyframes': keys, 'web_revision': document['revision']}
            if kind != 'planes': raise EditorError('Unknown export kind')
            result = []
            public = self._public(frames, document)
            for frame, row in zip(frames, public['frames']):
                entry = copy.deepcopy(frame['original_entry'])
                entry.update(images=frame['image'], source_frame_id=frame['id'],
                             source_frame_1based=frame['source_frame_1based'], time_s=frame['time_s'],
                             timestamp_ns=frame.get('timestamp_ns'), web_revision=document['revision'])
                entry['planes_latlon'] = [[p['lat'], p['lon']] for p in row['points']]
                entry['planes_pixel'] = [p['pixel'] for p in row['points']]
                result.append(entry)
            return result
