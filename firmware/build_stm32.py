"""STM32 yazılımını derler; --flash ile ST-LINK üzerinden karta yükler.

Gereken: STM32CubeIDE (derleyici ve yükleyici için) ve STM32Cube_FW_F4 paketi.
    python firmware/build_stm32.py [--flash] [--clean] [--servo-test | --imu-test | --usb-test]

--servo-test yalnızca servoları süren, --imu-test yalnızca IMU'ları okuyan test yazılımını derler.
"""
from __future__ import annotations

import argparse
import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD = Path("build") / "stm32"
ENTRY_POINTS = {
    "gimbal": "firmware/board/main.c",
    "servo_test": "firmware/board/servo_test.c",
    "imu_test": "firmware/board/imu_test.c",
    "usb_test": "firmware/board/usb_test.c",
    "vcp_test": "firmware/board/vcp_test.c",
}
SHARED_SOURCES = [
    "firmware/board/board_hw.c",
    "firmware/board/board_imu.c",
    "firmware/board/board_uart.c",
    "firmware/board/stm32f4xx_it.c",
    "firmware/board/mpu6050.c",
    "firmware/board/usb/board_usb.c",
    "firmware/app/app.c",
    "firmware/core/controller.c",
    "firmware/core/madgwick.c",
    "firmware/core/protocol.c",
    "firmware/core/tilt_filter.c",
]
# ST dosyaları uyarlandı: küçük değişiklikler dosya başlarında belirtilmiştir.
ST_ADAPTED = ["firmware/board/usb/usbd_conf.c", "firmware/board/usb/usbd_desc.c"]
HAL_MODULES = ["", "_cortex", "_dma", "_flash", "_flash_ex", "_gpio", "_i2c", "_i2c_ex", "_iwdg", "_pcd",
               "_pcd_ex", "_pwr", "_pwr_ex", "_rcc", "_rcc_ex", "_tim", "_tim_ex", "_uart"]
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
STRICT = ["-Wall", "-Wextra", "-Wshadow", "-Wdouble-promotion", "-Werror"]


def find_tool(pattern: str) -> str:
    matches = sorted(glob.glob(pattern))
    if not matches:
        sys.exit(f"Bulunamadi: {pattern}\nSTM32CubeIDE kurulu mu?")
    return matches[-1]


def find_firmware_package() -> Path:
    env = os.environ.get("STM32CUBE_F4")
    if env:
        return Path(env)
    repository = Path.home() / "STM32Cube" / "Repository"
    matches = sorted(path for path in repository.glob("STM32Cube_FW_F4_V*") if path.is_dir())
    if not matches:
        sys.exit("STM32Cube_FW_F4 paketi bulunamadi; STM32CUBE_F4 ortam degiskenini ayarlayin.")
    return matches[-1]


def run(command: list[str]) -> None:
    result = subprocess.run(command, cwd=ROOT)
    if result.returncode != 0:
        sys.exit(result.returncode)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flash", action="store_true", help="derleyip karta yukle")
    parser.add_argument("--clean", action="store_true", help="once onceki ciktilari sil")
    targets = parser.add_mutually_exclusive_group()
    targets.add_argument("--servo-test", action="store_true", help="servo test yazilimini derle")
    targets.add_argument("--imu-test", action="store_true", help="IMU test yazilimini derle")
    targets.add_argument("--usb-test", action="store_true", help="USB test yazilimini derle")
    targets.add_argument("--vcp-test", action="store_true", help="ST-LINK seri port test yazilimini derle")
    parser.add_argument("--servo", choices=("roll", "pitch", "shake"), default="roll",
                        help="--servo-test ile surulecek servo: roll (PE9), pitch (PE11), shake (PE13)")
    args = parser.parse_args()
    target = ("servo_test" if args.servo_test else "imu_test" if args.imu_test
              else "usb_test" if args.usb_test else "vcp_test" if args.vcp_test else "gimbal")
    our_sources = [ENTRY_POINTS[target], *SHARED_SOURCES]

    tool_dir = Path(find_tool("C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/*gnu-tools-for-stm32*/tools/bin/arm-none-eabi-gcc.exe")).parent
    gcc, size, objcopy = (str(tool_dir / f"arm-none-eabi-{name}.exe") for name in ("gcc", "size", "objcopy"))
    cube = find_firmware_package()
    hal = cube / "Drivers" / "STM32F4xx_HAL_Driver" / "Src"
    usb = cube / "Middlewares" / "ST" / "STM32_USB_Device_Library"
    cmsis = cube / "Drivers" / "CMSIS"
    device = cmsis / "Device" / "ST" / "STM32F4xx"

    if args.clean:
        shutil.rmtree(ROOT / BUILD, ignore_errors=True)
    (ROOT / BUILD).mkdir(parents=True, exist_ok=True)

    vendor = [hal / f"stm32f4xx_hal{module}.c" for module in HAL_MODULES]
    vendor.append(hal / "stm32f4xx_ll_usb.c")
    vendor += [usb / "Core" / "Src" / name for name in ("usbd_core.c", "usbd_ctlreq.c", "usbd_ioreq.c")]
    vendor.append(usb / "Class" / "CDC" / "Src" / "usbd_cdc.c")
    vendor.append(device / "Source" / "Templates" / "system_stm32f4xx.c")
    vendor.append(device / "Source" / "Templates" / "gcc" / "startup_stm32f407xx.s")

    includes = ["-Ifirmware/board", "-Ifirmware/board/usb", f"-I{cube / 'Drivers' / 'STM32F4xx_HAL_Driver' / 'Inc'}",
                f"-I{device / 'Include'}", f"-I{cmsis / 'Include'}", f"-I{usb / 'Core' / 'Inc'}",
                f"-I{usb / 'Class' / 'CDC' / 'Inc'}"]
    common = CPU + ["-std=c11", "-O2", "-g3", "-ffunction-sections", "-fdata-sections",
                    "-DUSE_HAL_DRIVER", "-DSTM32F407xx", "-DHSE_VALUE=8000000U",
                    f"-DSERVO_TEST_CHANNEL={('roll', 'pitch', 'shake').index(args.servo)}", *includes]

    objects = []
    for source in our_sources + ST_ADAPTED:
        out = BUILD / (source.replace("/", "_") + ".o")
        strict = STRICT if source in our_sources else []
        run([gcc, *common, *strict, "-c", source, "-o", str(out)])
        objects.append(str(out))
    for source in vendor:
        out = BUILD / (source.name + ".o")
        if not (ROOT / out).exists():
            run([gcc, *common, "-w", "-c", str(source), "-o", str(out)])
        objects.append(str(out))

    elf = BUILD / f"{target}.elf"
    binary = BUILD / f"{target}.bin"
    run([gcc, *CPU, "-Tfirmware/board/STM32F407VGTX_FLASH.ld", "--specs=nano.specs", "--specs=nosys.specs",
         "-Wl,--gc-sections", f"-Wl,-Map={BUILD / (target + '.map')}", "-Wl,--no-warn-rwx-segments", *objects,
         "-lm", "-o", str(elf)])
    run([objcopy, "-O", "binary", str(elf), str(binary)])
    run([size, str(elf)])
    print(f"Hazir: {elf}")

    if args.flash:
        programmer = find_tool("C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/*cubeprogrammer*/tools/bin/STM32_Programmer_CLI.exe")
        run([programmer, "-c", "port=SWD", "-w", str(elf), "-v", "-rst"])


if __name__ == "__main__":
    main()
