"""使用模拟 SPI 验证真实 IMU ID 驱动和应用，不依赖实物。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if compiler is None:
    raise SystemExit("需要 PATH 中可用的主机 GCC")
with tempfile.TemporaryDirectory(prefix="m0_imu_") as temporary:
    build = Path(temporary)
    for relative in ("driver/drv_imu660rc.c", "driver/drv_imu660rc.h",
                     "math/mahony.c", "math/mahony.h", "driver/drv_time.h", "app/app_imu.c", "app/app_imu.h", "tests/test_imu.c"):
        source = root / relative
        shutil.copy2(source, build / source.name)
    shutil.copy2(root / "tests/mock_imu.h", build / "ti_msp_dl_config.h")
    subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fanalyzer",
                    "drv_imu660rc.c", "app_imu.c", "mahony.c", "test_imu.c", "-o", "test_imu.exe"],
                   cwd=build, check=True)
    subprocess.run([str(build / "test_imu.exe")], cwd=build, check=True, timeout=5)
