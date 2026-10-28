import copy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request
import zipfile

from tools.plane_editor.core import PlaneStore, EditorError
from tools.plane_editor.fixture import create
from tools.plane_editor.geometry import camera_projection, project_world
from tools.plane_editor.prepare import calibrated_entry, native_bundle, selected_bundle
from tools.plane_editor.server import make_server


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=create(Path(self.temp.name)/'data');self.store=PlaneStore(self.root)
    def tearDown(self): self.temp.cleanup()
    def doc(self): return self.store.get_scene('fixture')['labels']
    def change(self, op, frame=0, **fields):
        return self.store.mutate(op, dict(client_id='test-client',scene_id='fixture',revision=self.doc()['revision'],frame_id=f'f{frame}',**fields))['labels']
    def add(self, frame=0, **fields): return self.change('point',frame,lat=37.46,lon=126.45,**fields)

    def test_get_and_export_do_not_write(self):
        original=(self.root/'labels/fixture.json').read_bytes()
        self.store.get_dataset();self.store.get_scene('fixture');self.store.export('fixture','planes');self.store.export('fixture','state')
        self.assertEqual(original,(self.root/'labels/fixture.json').read_bytes())

    def test_carry_preserves_existing_manual_and_stops_at_large_gap(self):
        self.add();self.change('point',2,plane_id=1,reuse=True,lat=37.461,lon=126.451)
        d=self.change('carry',0,target_frame_id='f3')
        self.assertEqual(d['frames'][1]['points'][0]['source'],'carried')
        self.assertEqual(d['frames'][2]['points'][0]['lat'],37.461)
        self.assertEqual(d['frames'][3]['points'],[])

    def test_delete_forward_no_resurrection_and_explicit_reuse(self):
        self.add();self.change('carry',0,target_frame_id='f2');self.change('delete',1,plane_id=1,scope='forward')
        d=self.change('carry',0,target_frame_id='f2');self.assertEqual(d['frames'][1]['points'],[])
        with self.assertRaises(EditorError): self.change('point',1,plane_id=1,lat=37.46,lon=126.45)
        self.change('point',1,plane_id=1,reuse=True,lat=37.46,lon=126.45)
        d=self.change('carry',1,target_frame_id='f2');self.assertEqual(d['frames'][2]['points'][0]['id'],1)

    def test_current_delete_blocks_only_current_and_reuse_keeps_future_block(self):
        self.add();self.change('carry',0,target_frame_id='f2');self.change('delete',1,plane_id=1,scope='current')
        d=self.doc();self.assertEqual(d['frames'][1]['points'],[]);self.assertEqual(d['frames'][2]['points'][0]['id'],1)
        path=self.root/'labels/fixture.json';d=json.loads(path.read_text());d['id_block_intervals']['1']=[[0,1],[3,None]];path.write_text(json.dumps(d))
        self.change('point',1,plane_id=1,reuse=True,lat=37.46,lon=126.45)
        self.assertIn([3,None],self.doc()['id_block_intervals']['1'])

    def test_time_weighted_interpolation(self):
        self.add();self.change('point',2,plane_id=1,reuse=True,lat=37.46,lon=126.454)
        d=self.change('interpolate',2,plane_id=1,all=True)
        self.assertAlmostEqual(d['frames'][1]['points'][0]['lon'],126.451,places=7)
        self.assertEqual(d['frames'][1]['points'][0]['source'],'interpolated')

    def test_manual_pixel_and_map_move_clear_override_id_zero(self):
        self.change('point',0,plane_id=0,reuse=True,lat=37.46,lon=126.45)
        d=self.change('point',0,plane_id=0,pixel_override=[123,234]);self.assertEqual(d['frames'][0]['points'][0]['pixel'],[123,234])
        d=self.change('point',0,plane_id=0,lat=37.461,lon=126.451);self.assertIsNone(d['frames'][0]['points'][0]['pixel'])

    def test_read_only_and_conflict_and_atomic_failure(self):
        self.store.set_mode('test-client',True)
        with self.assertRaises(EditorError) as e:self.add()
        self.assertEqual(e.exception.status,403);self.store.set_mode('test-client',False)
        with self.assertRaises(EditorError) as e:self.store.mutate('point',dict(client_id='test-client',scene_id='fixture',revision=99,frame_id='f0',lat=37.46,lon=126.45))
        self.assertEqual(e.exception.status,409)
        original=(self.root/'labels/fixture.json').read_bytes()
        with patch('tools.plane_editor.core.atomic_json',side_effect=OSError('disk failure')):
            with self.assertRaises(OSError):self.add()
        self.assertEqual(original,(self.root/'labels/fixture.json').read_bytes())

    def test_undo_revision_and_export_state(self):
        self.add();self.change('carry',0,target_frame_id='f2');d=self.change('undo')
        self.assertEqual(d['revision'],3);self.assertEqual(d['frames'][1]['points'],[])
        state=self.store.export('fixture','state');self.assertEqual(state['frame_point_ids'],{'0':[1]})
        plane=self.store.export('fixture','planes');self.assertEqual(plane[0]['planes_latlon'],[[37.46,126.45]])


class ProjectionTests(unittest.TestCase):
    def entry(self):return {'pose':[37.46,126.45,0,0,0,0], 'intrinsics':[[[100,0,320],[0,100,240],[0,0,1]]],
                           'extrinsics':[[[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1]]]}
    def test_axis_and_missing_rpy_gate(self):
        entry=self.entry();self.assertEqual(camera_projection([37.46,126.451],entry),[320,240])
        self.assertGreater(camera_projection([37.4605,126.451],entry)[0],320)
        self.assertIsNone(camera_projection([37.46,126.449],entry))
        missing=calibrated_entry({'intrinsics':entry['intrinsics'],'extrinsics':entry['extrinsics']},[37.46,126.45,90],[])
        self.assertFalse(missing['projection_available']);self.assertIsNone(camera_projection([37.46,126.451],missing))


class PrepareTests(unittest.TestCase):
    def test_selected_only_no_source_write(self):
        with tempfile.TemporaryDirectory() as temp:
            root=create(Path(temp)/'source');frames=json.loads((root/'scenes/fixture.json').read_text());labels=[];refs=[]
            for i,f in enumerate(frames):
                label=dict(id=f['id'],images=f['image'],pose=f['pose'],time_s=f['time_s'],timestamp_ns=f['timestamp_ns'],scene_use=i in (1,2));labels.append(label)
                if label['scene_use']:refs.append(dict(id=f['id'],image=f['image'],pose=f['pose'],time_s=f['time_s'],timestamp_ns=f['timestamp_ns']))
            (root/'selection_labels.json').write_text(json.dumps({'frames':labels}));manifest={'rules':{'scope':'one_scenario_per_selected_source_folder'},'scenarios':[{'scene_id':'fixture','source_scene':'sample','source':'thorlane','time_source':'test','labels_file':'selection_labels.json','selected_frame_ids':['f1','f2'],'selected_frames':refs,'selected_frame_count':2}]}
            mp=Path(temp)/'manifest.json';mp.write_text(json.dumps(manifest));old=(root/'selection_labels.json').read_bytes()
            dataset=selected_bundle(root,mp,Path(temp)/'output');self.assertEqual(dataset['scenes'][0]['frame_count'],2)
            output=json.loads((Path(temp)/'output/scenes/fixture/frames.json').read_text());self.assertEqual([f['id'] for f in output],['f1','f2'])
            self.assertEqual(output[0]['original_entry']['scene'],'sample');self.assertEqual(old,(root/'selection_labels.json').read_bytes())

    def test_native_id_zero_and_original_metadata_preserved(self):
        with tempfile.TemporaryDirectory() as temp:
            temp=Path(temp);maps=create(temp/'maps');gt=temp/'gt/session/front';gt.mkdir(parents=True)
            entry={'scene':'native-scene','token':1700000000,'pose':[37.46,126.45,2,1,2,3],
                   'images':'frame0.png','intrinsics':[[[100,0,320],[0,100,240],[0,0,1]]], 'private_marker':'preserve',
                   'planes_latlon':[[37.46,126.45]],'planes_pixel':[[10,20]]}
            (gt/'gt_meta.json').write_text(json.dumps([entry]));(gt/'gt_meta_plane_state.json').write_text(json.dumps({'next_plane_id':1,'frame_point_ids':{'0':[0]},'id_manual_keyframes':{'0':[0]}}))
            original=(gt/'gt_meta.json').read_bytes();dataset=native_bundle(temp/'gt',maps,maps,temp/'out')
            labels=json.loads((temp/'out'/dataset['scenes'][0]['labels_file']).read_text());self.assertEqual(labels['frames'][0]['points'][0]['id'],0)
            (temp/'out/dataset.json').write_text(json.dumps(dataset));store=PlaneStore(temp/'out')
            exported=store.export(dataset['scenes'][0]['id'],'planes')[0]
            self.assertEqual(exported['token'],1700000000);self.assertEqual(exported['scene'],'native-scene')
            self.assertEqual(exported['private_marker'],'preserve');self.assertEqual(exported['pose'],entry['pose'])
            self.assertEqual(store.export(dataset['scenes'][0]['id'],'state')['frame_point_ids'],{'0':[0]})
            self.assertEqual(original,(gt/'gt_meta.json').read_bytes())


class HTTPTests(unittest.TestCase):
    def test_http_host_origin_readonly_and_revision_consistent_bundle(self):
        with tempfile.TemporaryDirectory() as temp:
            root=create(Path(temp)/'data');server=make_server(root,port=0);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base=f'http://127.0.0.1:{server.server_port}'
            try:
                before=(root/'labels/fixture.json').read_bytes()
                data=urllib.request.urlopen(base+'/api/scene?id=fixture');self.assertEqual(data.status,200)
                request=urllib.request.Request(base+'/api/mode',data=json.dumps({'client_id':'http-test','read_only':True}).encode(),headers={'Content-Type':'application/json'})
                urllib.request.urlopen(request).read()
                request=urllib.request.Request(base+'/api/point',data=json.dumps({'client_id':'http-test','scene_id':'fixture','revision':0,'frame_id':'f0','lat':37.46,'lon':126.45}).encode(),headers={'Content-Type':'application/json'})
                with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(request)
                self.assertEqual(error.exception.code,403)
                blob=urllib.request.urlopen(base+'/api/export-bundle?scene=fixture&revision=0').read()
                with zipfile.ZipFile(io.BytesIO(blob)) as archive:
                    planes=json.loads(archive.read('gt_meta_plane.json'));state=json.loads(archive.read('gt_meta_plane_state.json'))
                    self.assertTrue(all(e['web_revision']==state['web_revision']==0 for e in planes))
                with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(base+'/api/export-bundle?scene=fixture&revision=1')
                self.assertEqual(error.exception.code,409)
                request=urllib.request.Request(base+'/api/dataset',headers={'Host':'evil.example:1'})
                with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(request)
                self.assertEqual(error.exception.code,403);self.assertEqual(before,(root/'labels/fixture.json').read_bytes())
            finally:server.shutdown();server.server_close();thread.join()


if __name__=='__main__':unittest.main()
