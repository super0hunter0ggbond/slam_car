"""直接编译纯数学PID库并验证数值行为。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="m0_pid_") as temporary:
    build = Path(temporary)
    for source in (root / "math/pid.c", root / "math/pid.h", root / "tests/test_pid.c"):
        shutil.copy2(source, build / source.name)
    compiler = shutil.which("gcc")
    if compiler is None:
        raise SystemExit("需要 PATH 中可用的主机 GCC")
    subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fanalyzer",
                    "pid.c", "test_pid.c", "-o", "test_pid.exe"], cwd=build, check=True)
    subprocess.run([str(build / "test_pid.exe")], cwd=build, check=True)
