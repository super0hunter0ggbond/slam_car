"""在临时目录编译真实驱动与应用，使用模拟 UART 验证队列和中断边界。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="m0_uart_") as temporary:
    build = Path(temporary)
    for folder in ("driver", "app"):
        for source in (root / folder).glob("*.[ch]"):
            shutil.copy2(source, build / source.name)
    shutil.copy2(root / "tests" / "mock_uart.h", build / "ti_msp_dl_config.h")
    shutil.copy2(root / "tests" / "test_uart.c", build / "test_uart.c")
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("需要 PATH 中可用的主机 GCC")
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fanalyzer",
               "drv_uart.c", "drv_time.c", "drv_buzzer.c", "app_uart.c", "app_telemetry.c",
               "test_uart.c", "-o", "test_uart.exe"]
    subprocess.run(command, cwd=build, check=True)
    subprocess.run([str(build / "test_uart.exe")], cwd=build, check=True)
