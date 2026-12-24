"""Run native firmware regression tests with Python 3 and GCC, without a board."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
includes = [
    ".", "application", "application/cmd", "modules", "modules/algorithm",
    "modules/motor", "modules/motor/DJImotor", "modules/motor/DMmotor",
    "modules/daemon", "modules/message_center", "modules/remote", "modules/referee",
    "bsp/can", "bsp/usart", "modules/can_comm",
]
with tempfile.TemporaryDirectory() as tmp:
    # Device declarations are supplied by host.c before including production code.
    for name in ("main can usart arm_math bsp_dwt bsp_log user_lib FreeRTOS task cmsis_os").split():
        (Path(tmp) / (name + ".h")).touch()
    exe = Path(tmp) / ("regression.exe" if os.name == "nt" else "regression")
    for mouse, video, shoot, sync, dual in (
        (0, 0, 1, 0, 0), (1, 0, 1, 0, 0), (1, 1, 1, 0, 0),
        (0, 0, 0, 0, 0), (0, 0, 1, 1, 0), (0, 0, 1, 0, 1),
    ):
        subprocess.run([
            "gcc", "-std=gnu17", "-O2", "-Wall", "-Werror", "-Wno-unused-variable",
            "-I" + tmp, *["-I" + inc for inc in includes], f"-DTEST_VIDEO={video}",
            f"-DTEST_MOUSE={mouse}", f"-DTEST_SHOOT={shoot}", f"-DTEST_SYNC={sync}", f"-DTEST_DUAL={dual}",
            "tests/host.c", "modules/referee/crc_ref.c", "-lm", "-o", str(exe),
        ], cwd=root, check=True)
        subprocess.run([str(exe)], check=True)
