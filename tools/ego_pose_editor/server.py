#!/usr/bin/env python3
"""Run the local editor: python3 server.py --data-dir BUNDLE --port 8765."""

import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

try:
    from .core import EditorError, PoseStore, safe_path
except ImportError:
    from core import EditorError, PoseStore, safe_path


class EditorHandler(BaseHTTPRequestHandler):
    server_version = "EgoPoseEditor/1"

    def __init__(self, *args, store, web_dir=None, **kwargs):
        self.store = store
        self.web_dir = Path(web_dir) if web_dir else Path(__file__).parent / "web"
        super().__init__(*args, **kwargs)

    def _check_host(self):
        host = self.headers.get("Host", "")
        try:
            parsed = urlsplit("http://" + host)
            valid = parsed.hostname in self.server.allowed_hosts and parsed.port == self.server.server_port
        except ValueError:
            raise EditorError("Invalid Host", 403)
        if not valid or parsed.username or parsed.password or parsed.path or parsed.query or parsed.fragment:
            raise EditorError("Use an allowed server address and port", 403)
        return host

    def _send_json(self, value, status=200):
        body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path):
        path = Path(path)
        try:
            handle = path.open("rb")
        except (FileNotFoundError, IsADirectoryError):
            raise EditorError("File not found", 404)
        except OSError:
            raise EditorError("File is not readable", 403)
        with handle:
            self.send_response(200)
            self.send_header("Content-Type", mimetypes.guess_type(str(path))[0] or "application/octet-stream")
            self.send_header("Content-Length", str(path.stat().st_size))
            self.send_header("Cache-Control", "no-cache")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            while True:
                chunk = handle.read(1024 * 1024)
                if not chunk:
                    break
                self.wfile.write(chunk)

    @staticmethod
    def _one(query, name):
        values = query.get(name, [])
        if len(values) != 1 or not values[0]:
            raise EditorError("Exactly one " + name + " is required")
        return values[0]

    def do_GET(self):
        try:
            self._check_host()
            parsed = urlsplit(self.path)
            path = unquote(parsed.path)
            query = parse_qs(parsed.query, keep_blank_values=True)
            if path == "/api/dataset":
                self._send_json(self.store.get_dataset())
            elif path == "/api/scene":
                self._send_json(self.store.get_scene(self._one(query, "id")))
            elif path == "/media":
                self._file(self.store.media_path(self._one(query, "scene"), self._one(query, "frame")))
            elif path.startswith("/data/"):
                self._file(safe_path(self.store.root, path[len("/data/"):]))
            elif path.startswith("/api/"):
                raise EditorError("Unknown endpoint", 404)
            else:
                self._file(safe_path(self.web_dir, "index.html" if path == "/" else path.lstrip("/")))
        except EditorError as exc:
            self._send_json({"error": str(exc)}, exc.status)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.log_error("GET failed: %s", exc)
            self._send_json({"error": "Internal server error"}, 500)

    def do_POST(self):
        try:
            host = self._check_host()
            origin = self.headers.get("Origin")
            if origin is not None and origin != "http://" + host:
                raise EditorError("Cross-origin writes are forbidden", 403)
            if self.headers.get("Sec-Fetch-Site") == "cross-site":
                raise EditorError("Cross-site writes are forbidden", 403)
            if self.headers.get_content_type() != "application/json":
                raise EditorError("Content-Type must be application/json", 415)
            if self.headers.get("Transfer-Encoding"):
                raise EditorError("Chunked requests are unsupported")
            try:
                length = int(self.headers.get("Content-Length", "-1"))
            except ValueError:
                raise EditorError("Invalid Content-Length")
            if not 0 < length <= 1024 * 1024:
                raise EditorError("Request body must be between 1 byte and 1 MiB", 413)
            try:
                payload = json.loads(self.rfile.read(length).decode("utf-8"), parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
            except (ValueError, UnicodeError):
                raise EditorError("Invalid JSON")
            path = urlsplit(self.path).path
            operations = {"/api/edit": "edit", "/api/scene-use": "scene-use", "/api/interpolate": "interpolate", "/api/undo": "undo"}
            if path not in operations:
                raise EditorError("Unknown endpoint", 404)
            self._send_json(self.store.mutate(operations[path], payload))
        except EditorError as exc:
            self._send_json({"error": str(exc)}, exc.status)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.log_error("POST failed: %s", exc)
            self._send_json({"error": "Internal server error; changes were not acknowledged"}, 500)


def make_server(data_dir, port=8765, web_dir=None, host="127.0.0.1", allowed_hosts=None):
    store = PoseStore(data_dir)
    handler = partial(EditorHandler, store=store, web_dir=web_dir)
    server = ThreadingHTTPServer((host, port), handler)
    server.allowed_hosts = {"127.0.0.1", "localhost", "::1"}
    server.allowed_hosts.update(name.lower() for name in (allowed_hosts or []))
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", required=True, type=Path)
    parser.add_argument("--port", default=8765, type=int)
    parser.add_argument("--host", default="127.0.0.1", help="Bind address; use 0.0.0.0 for remote browsers")
    parser.add_argument("--allowed-host", action="append", default=[], help="Allowed browser hostname or IP, without a port; repeat as needed")
    args = parser.parse_args()
    try:
        server = make_server(args.data_dir, args.port, host=args.host, allowed_hosts=args.allowed_host)
    except (EditorError, OSError) as exc:
        parser.exit(1, "Cannot start editor: " + str(exc) + "\n")
    print("Ego pose editor: http://127.0.0.1:%d (Ctrl-C to stop)" % server.server_port, flush=True)
    print("Listening on %s:%d" % (args.host, server.server_port), flush=True)
    for name in sorted(server.allowed_hosts):
        address = "[" + name + "]" if ":" in name else name
        print("  http://%s:%d" % (address, server.server_port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
