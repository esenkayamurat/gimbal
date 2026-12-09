"""Yer istasyonunu başlatır.

Donanımsız:  python groundstation/main.py --sim
Pi üzerinde: python3 groundstation/main.py --port /dev/serial0 --host 0.0.0.0
"""
from __future__ import annotations

import argparse
from pathlib import Path

from server import make_server
from sources import SerialSource, SimSource
from station import Station


def main() -> None:
    parser = argparse.ArgumentParser(description="Gimbal yer istasyonu")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--sim", action="store_true", help="donanım yerine sanal düzenek kullan")
    group.add_argument("--port", help="seri port, ör. /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=230400, help="Pi seri portu (USART2) hızı; USB'de önemsiz")
    parser.add_argument("--host", default="127.0.0.1", help="telefondan erişim için 0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8000)
    parser.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parent / "logs")
    args = parser.parse_args()

    source = SimSource() if args.sim else SerialSource(args.port, args.baud)
    station = Station(source, args.log_dir)
    server = make_server(station, args.host, args.http_port)
    station.start()
    print(f"Arayuz: http://{args.host}:{server.server_address[1]}  (durdurmak icin Ctrl+C)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        station.stop()


if __name__ == "__main__":
    main()
