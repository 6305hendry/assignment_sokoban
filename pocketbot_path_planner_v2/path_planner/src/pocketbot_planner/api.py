"""Dependency-free local JSON API server."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from .service import fields_response, plan_request
from .algorithms.task_fsm import TaskFSM

_fsm_sessions: dict[str, TaskFSM] = {}


class Handler(SimpleHTTPRequestHandler):
    def _send(self, status: int, payload: dict):
        body = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        origin = self.headers.get("Origin")
        if origin in ("http://127.0.0.1:5500", "http://localhost:5500", "http://127.0.0.1:8000", "http://localhost:8000", "null"):
            self.send_header("Access-Control-Allow-Origin", origin)
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self._send(204, {})

    def do_GET(self):
        if self.path == "/api/v2/health":
            return self._send(200, {"schema_version": 2, "status": "ready"})
        if self.path == "/api/v2/fields":
            return self._send(200, fields_response())
        if self.path.startswith("/api/"):
            return self._send(404, {"schema_version": 2, "status": "not_found"})
        if self.path == "/":
            self.path = "/index.html"
        if self.path.startswith("/assets/"):
            # Keep the source assets at the v2 project root while exposing only
            # their public asset subtree through the local web server.
            self.directory = str(Path(__file__).resolve().parents[3])
        super().do_GET()

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if size > 1_000_000:
                return self._send(413, {"schema_version": 2, "status": "invalid", "message": "Request too large"})
            data = json.loads(self.rfile.read(size) or b"{}")
        except (ValueError, json.JSONDecodeError):
            return self._send(400, {"schema_version": 2, "status": "invalid", "message": "Body must be JSON"})
        if self.path == "/api/v2/plan":
            result = plan_request(data)
            return self._send(200 if result["status"] != "invalid" else 422, result)
        if self.path == "/api/v2/transition":
            session_id = str(data.get("session_id", "default"))
            machine = _fsm_sessions.setdefault(session_id, TaskFSM())
            return self._send(200, {"schema_version": 2, **machine.apply(data.get("event", {}))})
        self._send(404, {"schema_version": 2, "status": "not_found"})

    def log_message(self, format, *args):
        print("[api] " + format % args)


def main():
    address = ("127.0.0.1", 8765)
    web_dir = Path(__file__).resolve().parents[3] / "web"
    server = ThreadingHTTPServer(address, partial(Handler, directory=str(web_dir)))
    print(f"Pocketbot planner v2: http://{address[0]}:{address[1]}")
    server.serve_forever()


if __name__ == "__main__":
    main()
