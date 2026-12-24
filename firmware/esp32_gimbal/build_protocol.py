from pathlib import Path
import subprocess
import sys

Import("env")

package = Path(env.subst("$PROJECT_DIR")).parent.parent
sdk = package / "include" / "SCServo_STS"
description = package.parent / "urdf_moveit" / "gimbal_v4_description"
generated = Path(env.subst("$BUILD_DIR")) / "generated"
subprocess.run([
    sys.executable, str(description / "scripts/joint_limits.py"),
    str(description / "urdf/gimbal_nominal_servo.urdf"), str(generated / "gimbal_limits.hpp"),
    "--cpp",
], check=True)
env.Append(CPPPATH=[str(sdk / "include" / "scservo"), str(generated)])
env.BuildSources(
    "$BUILD_DIR/sts_protocol", str(sdk / "src"), src_filter="-<*> +<SCS.cpp>"
)

try:
    revision = subprocess.check_output(
        ["git", "-C", str(package), "rev-parse", "--short=12", "HEAD"],
        text=True, stderr=subprocess.DEVNULL,
    ).strip()
except (OSError, subprocess.CalledProcessError):
    revision = "unknown"
env.Append(CPPDEFINES=[("GIMBAL_REVISION", '\\"' + revision + '\\"')])
