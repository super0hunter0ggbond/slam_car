"""模拟GPIO边沿及PWM寄存器，验证移植的真实电机/编码器驱动。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="m0_drive_") as temporary:
    build = Path(temporary)
    for relative in ("driver/drv_motor.c", "driver/drv_motor.h",
                     "driver/drv_encoder.c", "driver/drv_encoder.h",
                     "driver/drv_time.h", "driver/drv_rgb.h",
                     "app/app_drive.c", "app/app_drive.h", "app/app_imu.h", "driver/drv_imu660rc.h",
                     "app/pid_app.c", "app/pid_app.h", "math/pid.c", "math/pid.h",
                     "app/app_uart.c", "app/app_uart.h", "driver/drv_uart.h",
                     "tests/test_drive.c"):
        source = root / relative
        shutil.copy2(source, build / source.name)
    shutil.copy2(root / "tests/mock_drive.h", build / "ti_msp_dl_config.h")
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("需要 PATH 中可用的主机 GCC")
    for startup_yaw_rate in (0, 1):
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fanalyzer",
                        f"-DAPP_DRIVE_YAW_RATE_DEFAULT_ENABLE={startup_yaw_rate}",
                        "drv_motor.c", "drv_encoder.c", "app_drive.c", "app_uart.c", "pid_app.c", "pid.c",
                        "test_drive.c", "-o", "test_drive.exe"], cwd=build, check=True)
        subprocess.run([str(build / "test_drive.exe")], cwd=build, check=True)
        print(f"PASS: 角速度环上电默认使能={startup_yaw_rate}", flush=True)
