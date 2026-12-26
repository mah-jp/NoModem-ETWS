# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local mock Home Assistant HTTP server for host integration and fault tests."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import signal
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse


class MockState:
    def __init__(
        self,
        mode: str = "ok",
        status: int = 200,
        delay_ms: int = 0,
        response_body: str = '{"result":"ok"}',
        log_file: str | None = None,
    ) -> None:
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.default_mode = mode
        self.default_status = status
        self.default_delay_ms = delay_ms
        self.default_response_body = response_body
        self.mode = mode
        self.status = status
        self.delay_ms = delay_ms
        self.response_body = response_body
        self.sequence: list[dict[str, Any]] = []
        self.requests: list[dict[str, Any]] = []
        self.log_file = log_file

    def _write_log_unlocked(self) -> None:
        if not self.log_file:
            return
        tmp_path = f"{self.log_file}.tmp.{os.getpid()}"
        with open(tmp_path, "w", encoding="utf-8") as fh:
            json.dump({"requests": self.requests}, fh, ensure_ascii=False, indent=2)
        os.replace(tmp_path, self.log_file)

    def record_request(self, entry: dict[str, Any]) -> None:
        with self.lock:
            entry["index"] = len(self.requests)
            self.requests.append(entry)
            self._write_log_unlocked()

    def get_requests(self) -> list[dict[str, Any]]:
        with self.lock:
            return list(self.requests)

    def reset(self, keep_mode: bool = False) -> None:
        with self.lock:
            self.requests.clear()
            if not keep_mode:
                self.mode = self.default_mode
                self.status = self.default_status
                self.delay_ms = self.default_delay_ms
                self.response_body = self.default_response_body
                self.sequence.clear()
            self._write_log_unlocked()

    def configure(self, cfg: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            if "sequence" in cfg and isinstance(cfg["sequence"], list):
                self.sequence = [dict(item) for item in cfg["sequence"]]
            if "mode" in cfg:
                self.mode = str(cfg["mode"])
            if "status" in cfg:
                self.status = int(cfg["status"])
            elif "mode" in cfg:
                if self.mode == "ok":
                    self.status = 200
                elif self.mode in ("error", "error500", "500"):
                    self.status = 500
            if "delay_ms" in cfg:
                self.delay_ms = max(0, int(cfg["delay_ms"]))
            elif "delay_sec" in cfg:
                self.delay_ms = max(0, int(float(cfg["delay_sec"]) * 1000))
            elif "hang_sec" in cfg:
                self.delay_ms = max(0, int(float(cfg["hang_sec"]) * 1000))
            elif "mode" in cfg and self.mode in ("hang", "slow") and self.delay_ms == 0:
                self.delay_ms = 10000
            elif "mode" in cfg and self.mode in ("ok", "error", "error500", "500"):
                if "delay_ms" not in cfg and "delay_sec" not in cfg and "hang_sec" not in cfg:
                    self.delay_ms = 0
            if "body" in cfg:
                self.response_body = (
                    cfg["body"] if isinstance(cfg["body"], str) else json.dumps(cfg["body"])
                )
            return {
                "mode": self.mode,
                "status": self.status,
                "delay_ms": self.delay_ms,
                "sequence_len": len(self.sequence),
            }

    def next_behavior(self, query: dict[str, list[str]]) -> tuple[int, int, str]:
        with self.lock:
            if self.sequence:
                item = self.sequence.pop(0)
                mode = str(item.get("mode", self.mode))
                status = int(item.get("status", 500 if mode in ("error", "error500", "500") else 200))
                delay_ms = int(item.get("delay_ms", 10000 if mode in ("hang", "slow") else 0))
                body = item.get("body", self.response_body)
                if not isinstance(body, str):
                    body = json.dumps(body)
            else:
                mode = self.mode
                status = self.status
                delay_ms = self.delay_ms
                body = self.response_body

        if "mock_mode" in query and query["mock_mode"]:
            qmode = query["mock_mode"][0]
            if qmode == "ok":
                status = 200
                delay_ms = 0
            elif qmode in ("error", "error500", "500"):
                status = 500
                delay_ms = 0
            elif qmode in ("hang", "slow"):
                status = 200
                delay_ms = max(delay_ms, 10000)

        if "mock_status" in query and query["mock_status"]:
            status = int(query["mock_status"][0])
        if "mock_delay_ms" in query and query["mock_delay_ms"]:
            delay_ms = max(0, int(query["mock_delay_ms"][0]))
        elif "mock_hang_sec" in query and query["mock_hang_sec"]:
            delay_ms = max(0, int(float(query["mock_hang_sec"][0]) * 1000))

        if status >= 500 and body == '{"result":"ok"}':
            body = json.dumps({"error": "mock_internal_server_error", "status": status})

        return status, delay_ms, body


class MockThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address: tuple[str, int], RequestHandlerClass: type, state: MockState):
        self.mock_state = state
        super().__init__(server_address, RequestHandlerClass)


class MockHAHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        # Suppress default stderr HTTP access logs so test output stays clean.
        return

    def _read_body(self) -> bytes:
        length_hdr = self.headers.get("Content-Length")
        if length_hdr is not None:
            try:
                length = int(length_hdr)
            except ValueError:
                length = 0
            return self.rfile.read(max(0, length))
        if self.headers.get("Transfer-Encoding", "").lower() == "chunked":
            chunks: list[bytes] = []
            while True:
                line = self.rfile.readline()
                if not line:
                    break
                size = int(line.strip().split(b";", 1)[0], 16)
                if size == 0:
                    self.rfile.readline()
                    break
                chunks.append(self.rfile.read(size))
                self.rfile.readline()
            return b"".join(chunks)
        return b""

    def _send_json(self, status: int, payload: Any) -> None:
        body = payload if isinstance(payload, bytes) else json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self._send_raw(status, body, "application/json; charset=utf-8")

    def _send_raw(self, status: int, body: bytes, content_type: str = "application/json") -> None:
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)
            self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def _handle_control(self, method: str, parsed_path: str, query: dict[str, list[str]], body_bytes: bytes) -> bool:
        state: MockState = self.server.mock_state  # type: ignore[attr-defined]

        if parsed_path == "/__mock/health" and method == "GET":
            self._send_json(200, {"status": "ok", "recorded": len(state.get_requests())})
            return True

        if parsed_path == "/__mock/requests" and method == "GET":
            self._send_json(200, {"requests": state.get_requests()})
            return True

        if parsed_path == "/__mock/reset" and method in ("POST", "PUT", "GET"):
            keep_mode = query.get("keep_mode", ["0"])[0] in ("1", "true", "yes")
            state.reset(keep_mode=keep_mode)
            self._send_json(200, {"ok": True})
            return True

        if parsed_path == "/__mock/mode" and method in ("POST", "PUT", "GET"):
            cfg: dict[str, Any] = {}
            if body_bytes:
                try:
                    parsed = json.loads(body_bytes.decode("utf-8"))
                    if isinstance(parsed, dict):
                        cfg.update(parsed)
                except (UnicodeDecodeError, json.JSONDecodeError):
                    self._send_json(400, {"error": "invalid_json"})
                    return True
            for key in ("mode", "status", "delay_ms", "delay_sec", "hang_sec", "body"):
                if key in query and query[key]:
                    cfg[key] = query[key][0]
            result = state.configure(cfg)
            self._send_json(200, {"ok": True, **result})
            return True

        if parsed_path == "/__mock/shutdown" and method in ("POST", "GET"):
            self._send_json(200, {"ok": True, "shutting_down": True})
            state.stop_event.set()
            threading.Thread(target=self.server.shutdown, daemon=True).start()
            return True

        return False

    def _handle_any(self, method: str) -> None:
        state: MockState = self.server.mock_state  # type: ignore[attr-defined]
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query, keep_blank_values=True)
        body_bytes = self._read_body()

        if parsed.path.startswith("/__mock/"):
            if self._handle_control(method, parsed.path, query, body_bytes):
                return
            self._send_json(404, {"error": "unknown_control_endpoint"})
            return

        headers_dict = {k: v for k, v in self.headers.items()}
        try:
            body_text = body_bytes.decode("utf-8")
        except UnicodeDecodeError:
            body_text = body_bytes.decode("latin-1")

        body_json: Any = None
        json_valid = False
        if body_bytes:
            try:
                body_json = json.loads(body_text)
                json_valid = True
            except json.JSONDecodeError:
                body_json = None

        entry = {
            "timestamp": time.time(),
            "method": method,
            "path": parsed.path,
            "raw_path": self.path,
            "query": query,
            "headers": headers_dict,
            "authorization": self.headers.get("Authorization"),
            "content_type": self.headers.get("Content-Type"),
            "body_raw": body_text,
            "body_json": body_json,
            "json_valid": json_valid,
        }
        state.record_request(entry)

        status, delay_ms, resp_body = state.next_behavior(query)
        if delay_ms > 0:
            state.stop_event.wait(delay_ms / 1000.0)
            if state.stop_event.is_set():
                return

        self._send_raw(status, resp_body.encode("utf-8"))

    def do_GET(self) -> None:
        self._handle_any("GET")

    def do_POST(self) -> None:
        self._handle_any("POST")

    def do_PUT(self) -> None:
        self._handle_any("PUT")

    def do_PATCH(self) -> None:
        self._handle_any("PATCH")

    def do_DELETE(self) -> None:
        self._handle_any("DELETE")


def write_ready_file(path: str, port: int) -> None:
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp_path = f"{path}.tmp.{os.getpid()}"
    with open(tmp_path, "w", encoding="utf-8") as fh:
        fh.write(f"{port}\n")
    os.replace(tmp_path, path)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Mock Home Assistant HTTP server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=0, help="Bind port (default: 0 for ephemeral)")
    parser.add_argument("--ready-file", default=None, help="Write bound port to this file once listening")
    parser.add_argument("--log-file", default=None, help="Optional JSON file mirroring recorded requests")
    parser.add_argument("--mode", default="ok", choices=["ok", "error", "error500", "500", "hang", "slow"],
                        help="Initial response mode")
    parser.add_argument("--status", type=int, default=None, help="Initial HTTP status override")
    parser.add_argument("--delay-ms", type=int, default=0, help="Initial response delay in milliseconds")
    parser.add_argument("--body", default='{"result":"ok"}', help="Default response body")
    args = parser.parse_args(argv)

    initial_status = args.status
    if initial_status is None:
        initial_status = 500 if args.mode in ("error", "error500", "500") else 200
    initial_delay = args.delay_ms
    if args.mode in ("hang", "slow") and initial_delay == 0:
        initial_delay = 10000

    state = MockState(
        mode=args.mode,
        status=initial_status,
        delay_ms=initial_delay,
        response_body=args.body,
        log_file=args.log_file,
    )
    if args.log_file:
        state.reset(keep_mode=True)

    server = MockThreadingHTTPServer((args.host, args.port), MockHAHandler, state)
    bound_port = server.server_address[1]

    def _shutdown_handler(_signum: int, _frame: Any) -> None:
        state.stop_event.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown_handler)
    signal.signal(signal.SIGINT, _shutdown_handler)

    if args.ready_file:
        write_ready_file(args.ready_file, bound_port)
    print(f"MOCK_HA_PORT={bound_port}", flush=True)

    try:
        server.serve_forever()
    finally:
        state.stop_event.set()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
