#!/usr/bin/env python3
"""Prepare isolated aircraft labels referencing existing camera/map assets."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import struct


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def write(path, value):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n', encoding='utf-8')


def image_size(path):
    """Read image dimensions without loading pixels or requiring Pillow."""
    with Path(path).open('rb') as stream:
        first = stream.read(24)
        if first.startswith(b'\x89PNG\r\n\x1a\n'):
            return list(struct.unpack('>II', first[16:24]))
        if first[:2] != b'\xff\xd8': raise ValueError(f'Unsupported image: {path}')
        stream.seek(2)
        while True:
            byte = stream.read(1)
            if not byte: break
            if byte != b'\xff': continue
            marker = stream.read(1)
            while marker == b'\xff': marker = stream.read(1)
            if marker in (b'\xd8', b'\xd9') or b'\xd0' <= marker <= b'\xd7': continue
            size = struct.unpack('>H', stream.read(2))[0]
            if marker in [bytes([v]) for v in (0xc0, 0xc1, 0xc2, 0xc3, 0xc5, 0xc6, 0xc7, 0xc9, 0xca, 0xcb, 0xcd, 0xce, 0xcf)]:
                data = stream.read(5); height, width = struct.unpack('>HH', data[1:5]); return [width, height]
            stream.seek(size-2, 1)
    raise ValueError(f'Cannot read image dimensions: {path}')


def distortion_map(path):
    if not path or not Path(path).is_file(): return {}
    active = False; result = {}
    for line in Path(path).read_text().replace('\t', ' ').splitlines():
        if line.strip() == 'cam_int_distortion:': active = True; continue
        if not active or not line.strip() or line.lstrip().startswith('#'): continue
        if not line.startswith(' '): break
        match = re.match(r'\s*(\w+)\s*:\s*\[(.*)\]', line)
        if match: result[match[1]] = [float(x) for x in match[2].split(',') if x.strip()]
    return result


def calibrated_entry(original, ego_pose, distortion):
    entry = copy.deepcopy(original or {})
    nav = entry.get('nav_fusion') or {}
    old = entry.get('pose')
    measured_rpy = (isinstance(old, list) and len(old) >= 6
                    and all(isinstance(v, (int, float)) and math.isfinite(v) for v in old[3:5]))
    nav_rpy = all(isinstance(nav.get(k), (int, float)) and math.isfinite(nav[k]) for k in ('roll', 'pitch'))
    alt, roll, pitch = old[2:5] if measured_rpy else [nav.get('alt', 0), nav.get('roll', 0), nav.get('pitch', 0)]
    entry['pose'] = [ego_pose[0], ego_pose[1], alt or 0, roll or 0, pitch or 0, (90-ego_pose[2]) % 360]
    entry['ego_pose_compass'] = list(ego_pose)
    entry['pose_convention'] = 'lat_lon_alt_roll_pitch_ENU_yaw_deg; ego_pose_compass_heading_is_North_clockwise'
    entry['distortion'] = list(distortion or [])
    entry['projection_available'] = bool(entry.get('intrinsics') and entry.get('extrinsics') and (measured_rpy or nav_rpy))
    entry['roll_pitch_source'] = 'original_pose' if measured_rpy else 'nav_fusion' if nav_rpy else 'unmeasured_level_assumption_export_only'
    return entry


def empty_labels(identifier, frames):
    return {'schema_version': 1, 'scene_id': identifier, 'revision': 0, 'next_plane_id': 1,
            'id_block_intervals': {}, 'id_last_latlon': {},
            'frames': [{'id': f['id'], 'points': []} for f in frames], '_undo_history': []}


def register_scene(output, scene, frames, labels):
    identifier = scene['id']; scene = dict(scene, frame_count=len(frames),
        frames_file=f'scenes/{identifier}/frames.json', labels_file=f'labels/{identifier}.json')
    write(output/scene['frames_file'], frames); write(output/scene['labels_file'], labels)
    return scene


def selected_bundle(pose_data_dir, selection_manifest, output, calibration_json=None, intrinsic_yaml=None):
    root, output = Path(pose_data_dir).resolve(), Path(output).resolve()
    selection = read(selection_manifest); source = read(root/'dataset.json')
    if selection['rules']['scope'] != 'one_scenario_per_selected_source_folder':
        raise ValueError('Use the approved source-folder selection manifest')
    originals = {}
    if calibration_json:
        originals = {Path(row['images']).name: row for row in read(calibration_json)}
    distortion = distortion_map(intrinsic_yaml).get('front', [])
    scenes = []
    for selected in selection['scenarios']:
        live = read(root/selected['labels_file'])
        on = [(i, f) for i, f in enumerate(live['frames']) if f['scene_use']]
        if [f['id'] for i, f in on] != selected['selected_frame_ids']:
            raise ValueError(f'Selection changed: {selected["source_scene"]}')
        if len(on) != len(selected['selected_frames']) or len(on) != selected['selected_frame_count']:
            raise ValueError(f'Selected frame count mismatch: {selected["source_scene"]}')
        frames = []
        for (index, label), ref in zip(on, selected['selected_frames']):
            if (label['id'] != ref['id'] or label['pose'] != ref['pose'] or label['time_s'] != ref['time_s']
                    or label['images'] != ref['image'] or label.get('timestamp_ns') != ref.get('timestamp_ns')):
                raise ValueError(f'Pose/frame changed: {label["id"]}')
            image = (root/ref['image']).resolve()
            if not image.is_relative_to(root): raise ValueError('Image escapes source data root')
            original = originals.get(image.name) if selected['source'] == '260112' else None
            entry = calibrated_entry(original, label['pose'], distortion if original else [])
            entry.setdefault('scene', selected['source_scene'])
            entry.setdefault('token', int(label['timestamp_ns'])//1_000_000_000 if label.get('timestamp_ns') else label['time_s'])
            entry.setdefault('token_semantics', 'original_or_epoch_integer_seconds' if label.get('timestamp_ns') else 'nominal_source_seconds')
            entry.update(images=str(image), timestamp_ns=label.get('timestamp_ns'), time_s=label['time_s'],
                         source_frame_id=label['id'], source_frame_1based=index+1)
            frames.append({'id': label['id'], 'image': str(image), 'image_size': image_size(image),
                           'time_s': label['time_s'], 'timestamp_ns': label.get('timestamp_ns'),
                           'source_frame_1based': index+1, 'pose': list(label['pose']),
                           'projection_entry': entry, 'original_entry': entry})
        scene = {'id': selected['scene_id'], 'name': selected['source_scene'], 'source': selected['source'],
                 'camera': 'front', 'time_source': selected['time_source'], 'selected_only': True,
                 'calibration_available': bool(frames and frames[0]['projection_entry'].get('projection_available'))}
        scenes.append(register_scene(output, scene, frames, empty_labels(scene['id'], frames)))
    return {'schema_version': 1, 'asset_root': str(root), 'satellite': source['satellite'], 'scenes': scenes,
            'selection_policy': 'source_folder_scene_use_true_only', 'source_pose_data': str(root),
            'selection_manifest': str(Path(selection_manifest).resolve()), 'front_tele_available': False}


def native_bundle(gt_root, samples_root, map_data_dir, output, intrinsic_yaml=None):
    samples, map_root, output = Path(samples_root).resolve(), Path(map_data_dir).resolve(), Path(output).resolve()
    map_dataset = read(map_root/'dataset.json'); distortions = distortion_map(intrinsic_yaml)
    scenes = []
    for path in sorted(Path(gt_root).resolve().rglob('gt_meta.json')):
        plane_path = path.with_name('gt_meta_plane.json'); state_path = path.with_name('gt_meta_plane_state.json')
        entries = read(plane_path if plane_path.exists() else path)
        if not entries: continue
        side = read(state_path) if state_path.exists() else {}
        camera = path.parent.name; name = path.parent.parent.name + '/' + camera
        identifier = 'native_' + hashlib.sha256(str(path).encode()).hexdigest()[:16]
        frames, imported = [], []; next_id = int(side.get('next_plane_id', 1)); previous = {}
        first_ns = None
        for i, entry in enumerate(entries):
            original = copy.deepcopy(entry); pose = entry.get('pose')
            if not isinstance(pose, list) or len(pose) < 6: raise ValueError(f'Native six-value pose required: {path}:{i}')
            ego = [pose[0], pose[1], (90-pose[5]) % 360]
            image = (samples/entry['images']).resolve()
            if not image.is_relative_to(samples): raise ValueError('Native image escapes samples root')
            stamp = Path(entry['images']).stem
            timestamp = stamp if stamp.isdigit() and len(stamp) >= 18 else None
            if timestamp and first_ns is None: first_ns = int(timestamp)
            t = (int(timestamp)-first_ns)/1e9 if timestamp else float(i)
            original['distortion'] = distortions.get(camera, [])
            frames.append({'id': str(entry.get('source_frame_id', entry['images'])), 'image': str(image),
                           'image_size': image_size(image), 'time_s': t, 'timestamp_ns': timestamp,
                           'source_frame_1based': i+1, 'pose': ego, 'projection_entry': original,
                           'original_entry': original})
            coords = entry.get('planes_latlon', []); pixels = entry.get('planes_pixel', [])
            ids = side.get('frame_point_ids', {}).get(str(i), entry.get('planes_ids', [])); points = []
            for j, ll in enumerate(coords):
                if j < len(ids): pid = int(ids[j])
                else:
                    key = tuple(ll); pid = previous.get(key)
                    if pid is None: pid = next_id; next_id += 1
                next_id = max(next_id, pid+1)
                manual = i in side.get('id_manual_keyframes', {}).get(str(pid), [i])
                points.append({'id': pid, 'lat': ll[0], 'lon': ll[1],
                               'pixel_override': pixels[j] if j < len(pixels) else None,
                               'manual_keyframe': manual, 'source': 'imported'})
            previous = {(p['lat'], p['lon']): p['id'] for p in points}
            imported.append({'id': frames[-1]['id'], 'points': points})
        labels = empty_labels(identifier, frames)
        labels.update(frames=imported, next_plane_id=next_id,
                      id_block_intervals=side.get('id_block_intervals', {}),
                      id_last_latlon=side.get('id_last_latlon', {}))
        scene = {'id': identifier, 'name': name, 'source': 'native', 'camera': camera,
                 'source_gt': str(path), 'time_source': 'epoch_ns_filename_or_nominal_order',
                 'selected_only': False, 'calibration_available': True}
        scenes.append(register_scene(output, scene, frames, labels))
    return {'schema_version': 1, 'asset_root': str(map_root), 'satellite': map_dataset['satellite'],
            'scenes': scenes, 'selection_policy': 'explicit_native_GT_import', 'front_tele_available': False}


def prepare(args):
    output = Path(args.output_dir).resolve()
    if output.exists(): raise ValueError('Output already exists; choose a new directory to preserve labels')
    if args.pose_data_dir:
        if not args.selection_manifest: raise ValueError('--selection-manifest is required')
        dataset = selected_bundle(args.pose_data_dir, args.selection_manifest, output,
                                  args.calibration_json, args.cam_intrinsic_yaml)
    else:
        if not args.samples_root or not args.map_data_dir: raise ValueError('Native import requires samples/map roots')
        dataset = native_bundle(args.gt_root, args.samples_root, args.map_data_dir, output, args.cam_intrinsic_yaml)
    if not dataset['scenes']: raise ValueError('No source scenes found')
    write(output/'dataset.json', dataset)
    print(json.dumps({'output': str(output), 'scenes': len(dataset['scenes']),
                      'frames': sum(s['frame_count'] for s in dataset['scenes'])}, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--pose-data-dir', type=Path); mode.add_argument('--gt-root', type=Path)
    parser.add_argument('--selection-manifest', type=Path); parser.add_argument('--samples-root', type=Path)
    parser.add_argument('--map-data-dir', type=Path); parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--calibration-json', type=Path, default=Path('/mnt/archive/TD/ICN/preview_samples/data/icn/annos/dcv/260112/_20260112_144739_gse_dcv/front/gt_meta.json'))
    parser.add_argument('--cam-intrinsic-yaml', type=Path, default=Path('/mnt/archive/TD/ICN/preview_samples/data/icn/calibrations/cam_intrinsic.yaml'))
    args = parser.parse_args()
    try: prepare(args)
    except (ValueError, OSError, KeyError) as exc: parser.exit(1, f'Cannot prepare plane editor: {exc}\n')


if __name__ == '__main__': main()
