"""主机验证与 ARM 固件编译检查：产物写入 agents/tmp/fortress_climb。"""

import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[3]
TASK = Path(__file__).resolve().parent
OUT = ROOT / "agents/tmp/fortress_climb"


def run(cmd, *, env=None, log_path=None):
    result = subprocess.run(
        cmd,
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    output = result.stdout + result.stderr
    if log_path is not None:
        log_path.write_text(output, encoding="utf-8")
    if result.returncode != 0:
        print(output, end="", flush=True)
        result.check_returncode()
    return output


def main():
    OUT.mkdir(parents=True, exist_ok=True)

    # 1. 主机 C++23 编译并运行真实控制律与功率模型测试
    exe = OUT / "chassis_climb_test"
    compile_out = run(
        [
            "g++",
            "-std=c++23",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Wno-unknown-pragmas",
            "-Wno-deprecated-declarations",
            "-DEIGEN_DONT_VECTORIZE",
            "-DEIGEN_MAX_ALIGN_BYTES=0",
            "-I.",
            "-Ilib",
            "-isystem",
            "lib/third_party/eigen-3.4.0",
            str(TASK / "chassis_climb_test.cpp"),
            "lib/robot/chassis_matrix.cpp",
            "lib/power/motor_power.cpp",
            "lib/power/super_cap.cpp",
            "lib/pid/pid.cpp",
            "lib/motor/motor.cpp",
            "lib/motor/m3508.cpp",
            "-o",
            str(exe),
        ],
        log_path=OUT / "compile.log",
    )
    if compile_out.strip():
        print(compile_out, end="", flush=True)
    run_out = run([str(exe)], log_path=OUT / "run.log")
    print(run_out, end="", flush=True)

    # 2. app/jelly_sentry 受影响编译单元主机语法与类型检查
    for rel in ("app/jelly_sentry/chassis.cpp", "app/jelly_sentry/sentry.cpp", "app/jelly_sentry/referee.cpp"):
        out = run(
            [
                "g++",
                "-std=c++23",
                "-Wall",
                "-Wextra",
                "-Wno-unknown-pragmas",
                "-Wno-deprecated-declarations",
                "-DEIGEN_DONT_VECTORIZE",
                "-DEIGEN_MAX_ALIGN_BYTES=0",
                "-Iapp/jelly_sentry",
                "-Ilib",
                "-isystem",
                "lib/third_party/eigen-3.4.0",
                "-fsyntax-only",
                rel,
            ]
        )
        if out.strip():
            print(out, end="", flush=True)
        print(f"SYNTAX OK: {rel}", flush=True)

    # 3. ARM Cortex-M7 (jelly_sentry) 真实交叉编译
    env = dict(os.environ)
    extra_bins = [
        "/home/yang/SimMaster/tools/arm-none-eabi/linux-x64/bin",
        str(Path.home() / ".local/bin"),
    ]
    env["PATH"] = ":".join([*extra_bins, env.get("PATH", "")])
    arm_gxx = shutil.which("arm-none-eabi-g++", path=env["PATH"])
    if arm_gxx is None:
        print("ARM GCC not found; skipped cross-build.", flush=True)
        return

    ver = run([arm_gxx, "--version"], env=env).splitlines()[0]
    print(f"ARM GCC: {ver}", flush=True)
    arm_build = OUT / "arm_build"
    run(
        [
            "cmake",
            "-S",
            ".",
            "-B",
            str(arm_build),
            "-G",
            "Ninja",
            "-DRMPP_APP=jelly_sentry",
            "-DCMAKE_BUILD_TYPE=Debug",
        ],
        env=env,
        log_path=OUT / "arm_configure.log",
    )
    build_out = run(
        ["cmake", "--build", str(arm_build), "-j8"],
        env=env,
        log_path=OUT / "arm_build.log",
    )
    warnings = [line for line in build_out.splitlines() if "warning:" in line]
    print(f"ARM build succeeded (warnings: {len(warnings)})", flush=True)
    for line in build_out.splitlines():
        if any(tok in line for tok in ("FLASH:", "RAM", "DTCMRAM", "ITCMRAM", "warning:")):
            print(f"  {line}", flush=True)
    size_out = run(["arm-none-eabi-size", str(arm_build / "rmpp.elf")], env=env)
    print(size_out, end="", flush=True)


if __name__ == "__main__":
    main()
