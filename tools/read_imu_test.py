"""IMU test yazılımı çalışırken ölçümleri karttan SWD ile okur (program durmaz).

Kullanım: python tools/read_imu_test.py [--count 5]
"""
from __future__ import annotations

import argparse
import glob
import re
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ELF = ROOT / "build" / "stm32" / "imu_test.elf"
ENTRY = struct.Struct("<IIB3x8f")  # firmware/board/imu_test.c: imu_test_entry_t
NAMES = ("Platform (I2C1: PB6, PB9)", "Taban (I2C3: PA8, PC9)")


def tool(pattern: str) -> str:
    matches = sorted(glob.glob(pattern))
    if not matches:
        sys.exit(f"Bulunamadi: {pattern}")
    return matches[-1]


def state_address() -> int:
    nm = tool("C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/*gnu-tools-for-stm32*/tools/bin/arm-none-eabi-nm.exe")
    for line in subprocess.run([nm, str(ELF)], capture_output=True, text=True, check=True).stdout.splitlines():
        if line.endswith(" imu_test_state"):
            return int(line.split()[0], 16)
    sys.exit("imu_test_state bulunamadi; once: python firmware\\build_stm32.py --imu-test")


def read_words(programmer: str, address: int, count: int) -> bytes:
    out = subprocess.run([programmer, "-c", "port=SWD", "mode=HOTPLUG", "-r32", hex(address), hex(count * 4)],
                         capture_output=True, text=True).stdout
    words = []
    for line in out.splitlines():
        match = re.match(r"\s*0x[0-9A-Fa-f]{8}\s*:\s*((?:[0-9A-Fa-f]{8}\s*)+)$", line)
        if match:
            words += [int(w, 16) for w in match.group(1).split()]
    if len(words) < count:
        sys.exit("Kart okunamadi. USB bagli mi, IMU test yazilimi yuklu mu?")
    return struct.pack(f"<{count}I", *words[:count])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=5, help="kac kez okunacak")
    args = parser.parse_args()
    programmer = tool("C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/*cubeprogrammer*/tools/bin/STM32_Programmer_CLI.exe")
    address = state_address()
    words = ENTRY.size * 2 // 4
    for _ in range(args.count):
        raw = read_words(programmer, address, words)
        for i, name in enumerate(NAMES):
            reads, failures, present, ax, ay, az, gx, gy, gz, roll, pitch = ENTRY.unpack_from(raw, i * ENTRY.size)
            if present:
                print(f"{name}: roll {roll:6.1f}  pitch {pitch:6.1f}  |  ivme {ax:5.2f} {ay:5.2f} {az:5.2f} g"
                      f"  |  jiro {gx:6.1f} {gy:6.1f} {gz:6.1f} d/s  (hata {failures}/{reads})")
            else:
                print(f"{name}: YANIT YOK (hata {failures}/{reads})")
        print()
        time.sleep(0.5)


if __name__ == "__main__":
    main()
