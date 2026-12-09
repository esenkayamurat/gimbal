"""Web arayüzü: yalnızca Python standart kütüphanesi, internet gerektirmez."""
from __future__ import annotations

import json
import re
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import protocol as p
from station import Station

_STATIC = Path(__file__).resolve().parent / "static"
_MAX_BODY = 4096
_EVENT_INTERVAL_S = 0.1
_LOG_NAME = re.compile(r"^[\w.-]+\.csv$")
DEFAULT_SETTINGS = {"kp": 1.0, "ki": 8.0, "kd": 0.0, "lead_ms": 30, "amp": 0.0, "freq": 1.0,
                    "ref_roll": 0.0, "ref_pitch": 0.0}


def build_command(body: dict) -> bytes:
    """Arayüzden gelen isteği protokol komutuna çevirir; geçersizse ValueError."""
    kind = body.get("cmd")
    try:
        if kind == "mode":
            return p.cmd_mode(body["value"])
        if kind == "filter":
            return p.cmd_filter(body["value"])
        if kind == "gains":
            return p.cmd_gains(float(body["kp"]), float(body["ki"]), float(body["kd"]))
        if kind == "lead":
            return p.cmd_lead(float(body["seconds"]))
        if kind == "ref":
            return p.cmd_ref(float(body["roll"]), float(body["pitch"]))
        if kind == "shake":
            return p.cmd_shake(float(body["amp"]), float(body["freq"]))
    except (KeyError, TypeError) as exc:
        raise ValueError(f"eksik alan: {exc}") from exc
    raise ValueError(f"bilinmeyen komut: {kind}")


def settings_from_command(body: dict) -> dict:
    """Kabul edilen komutun, sayfa yenilenince kaydırıcılarda görünecek karşılığı."""
    kind = body.get("cmd")
    if kind == "gains":
        return {"kp": float(body["kp"]), "ki": float(body["ki"]), "kd": float(body["kd"])}
    if kind == "lead":
        return {"lead_ms": float(body["seconds"]) * 1000.0}
    if kind == "ref":
        return {"ref_roll": float(body["roll"]), "ref_pitch": float(body["pitch"])}
    if kind == "shake":
        return {"amp": float(body["amp"]), "freq": float(body["freq"])}
    return {}


def make_handler(station: Station):
    settings = dict(DEFAULT_SETTINGS)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:
            pass

        def _send(self, status: int, body: bytes, content_type: str, extra: dict | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for key, value in (extra or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, data) -> None:
            self._send(status, json.dumps(data).encode(), "application/json")

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/":
                self._send(200, (_STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif path == "/api/status":
                self._json(200, station.status())
            elif path == "/api/defaults":
                self._json(200, settings)
            elif path == "/api/logs":
                self._json(200, station.list_logs())
            elif path.startswith("/api/logs/"):
                self._download(path.rsplit("/", 1)[1])
            elif path == "/events":
                self._events()
            else:
                self._json(404, {"error": "bulunamadi"})

        def _download(self, name: str) -> None:
            known = {item["name"] for item in station.list_logs()}
            if not _LOG_NAME.match(name) or name not in known:
                self._json(404, {"error": "dosya yok"})
                return
            self._send(200, (station.log_dir / name).read_bytes(), "text/csv",
                       {"Content-Disposition": f'attachment; filename="{name}"'})

        def _events(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            cursor = 0
            try:
                while True:
                    samples, cursor = station.samples_since(cursor)
                    message = json.dumps({"samples": samples, "status": station.status()})
                    self.wfile.write(f"data: {message}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(_EVENT_INTERVAL_S)
            except (BrokenPipeError, ConnectionError, OSError):
                pass

        def do_POST(self) -> None:
            # JSON zorunluluğu, başka bir web sitesinin servoları oynatmasını engeller.
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self._json(415, {"error": "application/json gerekli"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = -1
            if length < 0 or length > _MAX_BODY:
                self._json(413, {"error": "gecersiz boyut"})
                return
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("nesne bekleniyor")
                self._route_post(self.path.split("?", 1)[0], body)
            except (TypeError, ValueError) as exc:
                self._json(400, {"error": str(exc)})

        def _route_post(self, path: str, body: dict) -> None:
            if path == "/api/command":
                result = station.send_command(build_command(body))
                if result == "ok":
                    settings.update(settings_from_command(body))
                self._json(200, {"result": result})
            elif path == "/api/record/start":
                self._json(200, {"name": station.start_recording()})
            elif path == "/api/record/stop":
                station.stop_recording()
                self._json(200, {"ok": True})
            elif path == "/api/test/start":
                started = station.start_test(float(body.get("amp", 10)), float(body.get("freq", 1)),
                                             float(body.get("phase_s", 10)))
                self._json(200 if started else 409, {"started": started})
            elif path == "/api/test/cancel":
                station.cancel_test()
                self._json(200, {"ok": True})
            else:
                self._json(404, {"error": "bulunamadi"})

    return Handler


def make_server(station: Station, host: str, port: int) -> ThreadingHTTPServer:
    server = ThreadingHTTPServer((host, port), make_handler(station))
    server.daemon_threads = True
    return server
