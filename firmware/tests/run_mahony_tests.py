"""用已知姿态和旋转轨迹验证独立Mahony数学模块。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shutil.which("gcc")
if compiler is None:
    raise SystemExit("需要 PATH 中可用的主机 GCC")
with tempfile.TemporaryDirectory(prefix="m0_mahony_") as temporary:
    build = Path(temporary)
    for relative in ("math/mahony.c", "math/mahony.h", "tests/test_mahony.c"):
        source = root / relative
        shutil.copy2(source, build / source.name)
    subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fanalyzer",
                    "mahony.c", "test_mahony.c", "-o", "test_mahony.exe"], cwd=build, check=True)
    subprocess.run([str(build / "test_mahony.exe")], cwd=build, check=True, timeout=5)
