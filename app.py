"""Small standard-library-only local server for the Duet live path prototype.

Run: python3 app.py
Then open: http://127.0.0.1:8765
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import json
import logging
import mimetypes
import pathlib
import os
import threading
from urllib.parse import parse_qs, urlsplit

from engine import Engine, CONFIG

ROOT = Path(__file__).resolve().parent
ENGINE = Engine(os.environ.get("PLOTTER_BRIDGE_MODE", "mac-http"))
HOST = os.environ.get("PLOTTER_HOST", "127.0.0.1")
PORT = int(os.environ.get("PLOTTER_PORT", "8765"))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        logging.info("%s - %s", self.address_string(), fmt % args)

    def send_json(self, obj, status=200):
        content = json.dumps(obj, separators=(",", ":")).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/api/state":
            query = parse_qs(urlsplit(self.path).query)
            since = query.get("trace_since", ["0"])[0]
            if not since.isascii() or not since.isdigit() or len(since) > 12:
                return self.send_json({"error": "Invalid trace offset"}, 400)
            return self.send_json(ENGINE.state(query.get("revision", [None])[0],
                                               query.get("trace_revision", [None])[0], int(since)))
        if path == "/api/config":
            config = dict(CONFIG)
            return self.send_json(config)
        if path == "/api/diagnostics.csv":
            file = ENGINE.log_path()
            if file is None or not file.is_file():
                return self.send_json({"error": "No diagnostic run available"}, 404)
            content = file.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{file.name}"')
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
            return
        allowed = {"/": ROOT / "static" / "index.html"}
        file = allowed.get(path)
        if not file or not file.is_file():
            return self.send_json({"error": "Not found"}, 404)
        content = file.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def send_gcode(self, content):
        data = content.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Disposition", 'attachment; filename="offline_path_benchmark.gcode"')
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        path = urlsplit(self.path).path
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 4_000_000:
            return self.send_json({"error": "JSON request missing or too large"}, 413)
        try:
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            if path == "/api/export":
                return self.send_gcode(ENGINE.export_gcode(body))
            if path == "/api/timeline-preview":
                return self.send_json(ENGINE.preview_timeline(body["playback_factor"]))
            if path == "/api/timeline":
                result = ENGINE.set_path(body["timeline"], body["box"], timeline=True,
                                         first_frame=body.get("first_frame", 1), last_frame=body.get("last_frame"),
                                         resample_tolerance_mm=body.get("resample_tolerance_mm", 0),
                                         lookahead=body.get("lookahead", False),
                                         playback_factor=body.get("playback_factor", 1.))
            elif path == "/api/load":
                result = ENGINE.set_path(body["points"], body["box"])
            elif path == "/api/connect":
                result = ENGINE.connect(body["url"], body.get("password", ""))
            elif path == "/api/play":
                result = ENGINE.start(body)
            elif path == "/api/stop":
                result = ENGINE.stop()
            else:
                return self.send_json({"error": "Not found"}, 404)
            return self.send_json(result)
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            return self.send_json({"error": str(exc)}, 400)
        except Exception as exc:
            logging.exception("Request failed")
            return self.send_json({"error": str(exc)}, 502)


def main():
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s: %(message)s")
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"Drawing Machine Toolpath Simulator ({ENGINE.bridge_mode}): http://{HOST}:{PORT}", flush=True)
    print("Simulation is default. Live mode requires deliberate selection and an idle, homed machine.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ENGINE.stop()
        server.server_close()


if __name__ == "__main__":
    main()
