#!/usr/bin/env python3
"""Serve the aircraft map editor over a trusted LAN or Tailscale address."""
import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import io
import mimetypes
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit
import zipfile

try:
    from .core import EditorError, PlaneStore, safe_path
except ImportError:
    from core import EditorError, PlaneStore, safe_path


class Handler(BaseHTTPRequestHandler):
    server_version = 'ICNPlaneEditor/1'

    def __init__(self, *args, store, **kwargs):
        self.store = store; self.web_root = Path(__file__).parent/'web'
        super().__init__(*args, **kwargs)

    def _host(self):
        host = self.headers.get('Host', '')
        try:
            parsed = urlsplit('http://'+host)
            valid = parsed.hostname in self.server.allowed_hosts and parsed.port == self.server.server_port
        except ValueError: valid = False
        if not valid or parsed.username or parsed.password or parsed.path or parsed.query or parsed.fragment:
            raise EditorError('Use an allowed server address and port', 403)
        return host

    def _json(self, payload, status=200, filename=None):
        body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status); self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body))); self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        if filename: self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
        self.end_headers(); self.wfile.write(body)

    def _file(self, path):
        path = Path(path)
        try: stream = path.open('rb')
        except (FileNotFoundError, IsADirectoryError): raise EditorError('File not found', 404)
        with stream:
            self.send_response(200); self.send_header('Content-Type', mimetypes.guess_type(path)[0] or 'application/octet-stream')
            self.send_header('Content-Length', str(path.stat().st_size)); self.send_header('Cache-Control', 'no-cache')
            self.send_header('X-Content-Type-Options', 'nosniff'); self.end_headers()
            while chunk := stream.read(1024*1024): self.wfile.write(chunk)

    @staticmethod
    def _one(query, name):
        values = query.get(name, [])
        if len(values) != 1 or not values[0]: raise EditorError('Exactly one '+name+' is required')
        return values[0]

    def do_GET(self):
        try:
            self._host(); parsed = urlsplit(self.path); path = unquote(parsed.path); query = parse_qs(parsed.query)
            if path == '/api/dataset': self._json(self.store.get_dataset())
            elif path == '/api/scene': self._json(self.store.get_scene(self._one(query, 'id')))
            elif path == '/api/export':
                kind = self._one(query, 'kind'); payload = self.store.export(self._one(query, 'scene'), kind)
                self._json(payload, filename='gt_meta_plane_state.json' if kind == 'state' else 'gt_meta_plane.json')
            elif path == '/api/export-bundle':
                scene_id = self._one(query, 'scene')
                try: revision = int(self._one(query, 'revision'))
                except ValueError: raise EditorError('Invalid export revision')
                with self.store.lock:
                    _, _, document = self.store._load(scene_id)
                    if revision != document['revision']: raise EditorError('Export revision changed; reload the scene', 409)
                    planes = self.store.export(scene_id, 'planes'); state = self.store.export(scene_id, 'state')
                data = io.BytesIO()
                with zipfile.ZipFile(data, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
                    for name, payload in [('gt_meta_plane.json', planes), ('gt_meta_plane_state.json', state)]:
                        archive.writestr(name, json.dumps(payload, ensure_ascii=False, allow_nan=False, indent=2))
                body = data.getvalue(); self.send_response(200); self.send_header('Content-Type', 'application/zip')
                self.send_header('Content-Disposition', 'attachment; filename="plane_annotations.zip"')
                self.send_header('Content-Length', str(len(body))); self.send_header('Cache-Control', 'no-store')
                self.end_headers(); self.wfile.write(body)
            elif path == '/media': self._file(self.store.media_path(self._one(query, 'scene'), self._one(query, 'frame')))
            elif path.startswith('/data/'): self._file(self.store.asset_path(path[6:]))
            elif path.startswith('/api/'): raise EditorError('Unknown endpoint', 404)
            else: self._file(safe_path(self.web_root, 'index.html' if path == '/' else path.lstrip('/')))
        except EditorError as exc: self._json({'error': str(exc)}, exc.status)
        except (BrokenPipeError, ConnectionResetError): pass
        except Exception as exc:
            self.log_error('GET failed: %s', exc); self._json({'error': 'Internal server error'}, 500)

    def do_POST(self):
        try:
            host = self._host(); origin = self.headers.get('Origin')
            if origin is not None and origin != 'http://'+host: raise EditorError('Cross-origin writes forbidden', 403)
            if self.headers.get('Sec-Fetch-Site') == 'cross-site': raise EditorError('Cross-site writes forbidden', 403)
            if self.headers.get_content_type() != 'application/json': raise EditorError('JSON required', 415)
            if self.headers.get('Transfer-Encoding'): raise EditorError('Chunked requests unsupported')
            try: length = int(self.headers.get('Content-Length', '-1'))
            except ValueError: raise EditorError('Invalid content length')
            if not 0 < length <= 1024*1024: raise EditorError('Invalid request size', 413)
            try:
                payload = json.loads(self.rfile.read(length).decode(), parse_constant=lambda v: (_ for _ in ()).throw(ValueError(v)))
            except (UnicodeError, ValueError): raise EditorError('Invalid JSON')
            if not isinstance(payload, dict): raise EditorError('JSON object required')
            path = urlsplit(self.path).path
            if path == '/api/mode': result = self.store.set_mode(payload.get('client_id'), payload.get('read_only'))
            else:
                operation = {'/api/point': 'point', '/api/delete': 'delete', '/api/carry': 'carry',
                             '/api/interpolate': 'interpolate', '/api/undo': 'undo'}.get(path)
                if operation is None: raise EditorError('Unknown endpoint', 404)
                result = self.store.mutate(operation, payload)
            self._json(result)
        except EditorError as exc: self._json({'error': str(exc)}, exc.status)
        except (BrokenPipeError, ConnectionResetError): pass
        except Exception as exc:
            self.log_error('POST failed: %s', exc)
            self._json({'error': 'Save failed; changes were not acknowledged'}, 500)


def make_server(data_dir, port=8766, host='127.0.0.1', allowed_hosts=None, read_only=False):
    store = PlaneStore(data_dir, read_only=read_only)
    server = ThreadingHTTPServer((host, port), partial(Handler, store=store))
    server.allowed_hosts = {'127.0.0.1', 'localhost', '::1'}
    server.allowed_hosts.update(name.lower() for name in allowed_hosts or [])
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-dir', type=Path, required=True); parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8766); parser.add_argument('--allowed-host', action='append', default=[])
    parser.add_argument('--read-only', action='store_true'); args = parser.parse_args()
    try: server = make_server(args.data_dir, args.port, args.host, args.allowed_host, args.read_only)
    except (EditorError, OSError) as exc: parser.exit(1, f'Cannot start plane editor: {exc}\n')
    print(f'Aircraft editor listening on {args.host}:{server.server_port}', flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()


if __name__ == '__main__': main()
