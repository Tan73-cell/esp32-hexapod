"""Build and run the host tests without connecting to the robot."""

import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
COMMON = [
    "main/robot_gait.c",
    "main/robot_kinematics.c",
    "main/robot_joint_calibration.c",
    "main/robot_leg_motion.c",
    "tests/host/mock.c",
]


def main():
    compiler = os.environ.get("CC", "gcc")
    flags = ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Itests/host", "-Imain"]
    with tempfile.TemporaryDirectory(dir=ROOT, prefix="build-host-") as out:
        for name in ("trajectory", "protection"):
            program = Path(out) / (name + (".exe" if os.name == "nt" else ""))
            subprocess.run(
                [compiler, *flags, *COMMON, f"tests/{name}.c", "-lm", "-o", program],
                cwd=ROOT, check=True,
            )
            subprocess.run([program], cwd=ROOT, check=True)
            if name == "protection":
                subprocess.run([program, "failed"], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
