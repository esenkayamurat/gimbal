@echo off
rem Cekirdek kodu derler, testleri ve benzetimi calistirir. Gereken: gcc ve python.
cd /d "%~dp0"
if not exist build mkdir build

set FLAGS=-std=c11 -O2 -Wall -Wextra -Wshadow -Wdouble-promotion -Werror
set CORE=firmware\core\tilt_filter.c firmware\core\controller.c firmware\core\protocol.c firmware\core\madgwick.c firmware\app\app.c sim\plant.c

gcc %FLAGS% tests\test_core.c %CORE% -o build\test_core.exe -lm || exit /b 1
build\test_core.exe || exit /b 1

gcc %FLAGS% sim\sim_main.c %CORE% -o build\sim.exe -lm || exit /b 1
build\sim.exe || exit /b 1

gcc %FLAGS% sim\filter_compare.c %CORE% -o build\filter_compare.exe -lm || exit /b 1
build\filter_compare.exe || exit /b 1

gcc %FLAGS% -shared -static sim\sim_device.c %CORE% -o build\sim_device.dll -lm || exit /b 1

python tests\test_protocol.py || exit /b 1
python tests\test_groundstation.py || exit /b 1
python tools\plot_sim.py || exit /b 1
echo.
echo Tamamlandi. Grafik: build\sim_karsilastirma.png
