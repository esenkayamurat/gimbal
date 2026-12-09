"""Bu bilgisayar telemetriyi yetiştirebiliyor mu? Pi 1'de çalıştırıp sonucu kontrol edin."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "groundstation"))

import protocol as p  # noqa: E402

TELEMETRY_RATE_HZ = 250
FRAMES = 5000

frame = p.encode(p.TYPE_TELEMETRY, 0, bytes(p.TELEMETRY_SIZE))
stream = frame * FRAMES
parser = p.Parser()

start = time.perf_counter()
decoded = 0
for offset in range(0, len(stream), 320):
    for item in parser.feed(stream[offset:offset + 320]):
        p.decode_telemetry(item.payload)
        decoded += 1
elapsed = time.perf_counter() - start

rate = decoded / elapsed
print(f"{decoded} cerceve, {elapsed:.3f} sn -> saniyede {rate:.0f} cerceve")
print(f"250 Hz telemetri icin islemci payi (yalniz cozumleme): %{TELEMETRY_RATE_HZ / rate * 100:.1f}")
