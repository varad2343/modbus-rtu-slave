#!/usr/bin/env python3
"""Build and run every check for the Modbus RTU slave.

    python run_tests.py              host unit/fuzz tests + Cortex-M0+ compile check
    python run_tests.py --sanitize   same, host build with ASan + UBSan (GCC/Clang on Linux)
    python run_tests.py --skip-arm   host tests only

Compiler: $CC if set, otherwise `gcc` from PATH.
Exit status is non-zero if anything fails.
"""
import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent

CORE_SOURCES = ["src/mb_crc.c", "src/mb_slave.c"]
TEST_SOURCES = [
    "tests/test_main.c",
    "tests/fake_hal.c",
    "tests/test_crc.c",
    "tests/test_pdu.c",
    "tests/test_timing.c",
    "tests/test_fuzz.c",
]
PORT_SOURCES = ["port/cortex_m0plus/mb_port_m0plus.c"]

WARN_CORE = ["-Wall", "-Wextra", "-Wpedantic", "-Wconversion", "-Wsign-conversion",
             "-Wshadow", "-Wstrict-prototypes", "-Wmissing-prototypes", "-Werror"]
WARN_TEST = ["-Wall", "-Wextra", "-Werror"]

ARM_CC = "arm-none-eabi-gcc"
ARM_SIZE = "arm-none-eabi-size"
ARM_FLAGS = ["-mcpu=cortex-m0plus", "-mthumb", "-std=c11", "-Os", "-ffreestanding",
             "-ffunction-sections", "-fdata-sections"]


def banner(msg):
    print("\n=== " + msg + " ===", flush=True)


VERBOSE = True


def run(cmd, cwd=None):
    if VERBOSE:
        print("$ " + " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], cwd=cwd).returncode


def host_cc():
    cc = os.environ.get("CC") or "gcc"
    if shutil.which(cc) is None and not Path(cc).exists():
        sys.exit(f"ERROR: host compiler '{cc}' not found (set CC or put gcc on PATH)")
    return cc


def build_host(root, out_dir, sanitize=False):
    """Compile core (strict warnings) + tests into one executable. Returns its path or None."""
    cc = host_cc()
    out_dir.mkdir(parents=True, exist_ok=True)
    common = ["-std=c11", "-O1", "-g", "-I", root / "include", "-I", root / "tests"]
    if sanitize:
        common += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                   "-fno-sanitize-recover=all"]
    objs = []
    for src in CORE_SOURCES:
        obj = out_dir / (Path(src).stem + ".o")
        if run([cc, *common, *WARN_CORE, "-c", root / src, "-o", obj]) != 0:
            return None
        objs.append(obj)
    for src in TEST_SOURCES:
        obj = out_dir / (Path(src).stem + ".o")
        if run([cc, *common, *WARN_TEST, "-c", root / src, "-o", obj]) != 0:
            return None
        objs.append(obj)
    exe = out_dir / ("test_modbus.exe" if os.name == "nt" else "test_modbus")
    link = [cc, *objs, "-o", exe]
    if sanitize:
        link += ["-fsanitize=address,undefined"]
    if run(link) != 0:
        return None
    return exe


def arm_check(root, out_dir):
    if shutil.which(ARM_CC) is None:
        print(f"ERROR: {ARM_CC} not found on PATH (use --skip-arm to skip)")
        return False
    out_dir.mkdir(parents=True, exist_ok=True)
    objs = []
    for src in CORE_SOURCES + PORT_SOURCES:
        obj = out_dir / (Path(src).stem + ".o")
        if run([ARM_CC, *ARM_FLAGS, *WARN_CORE, "-I", root / "include", "-c", root / src,
                "-o", obj]) != 0:
            return False
        objs.append(obj)
    if shutil.which(ARM_SIZE):
        run([ARM_SIZE, *objs])
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sanitize", action="store_true")
    ap.add_argument("--skip-arm", action="store_true")
    args = ap.parse_args()

    build = ROOT / "build"
    failures = []

    banner("host build")
    exe = build_host(ROOT, build / ("host-san" if args.sanitize else "host"), args.sanitize)
    if exe is None:
        failures.append("host build")
    else:
        banner("host tests")
        if run([exe]) != 0:
            failures.append("host tests")

    if not args.skip_arm:
        banner("Cortex-M0+ compile-only check")
        if not arm_check(ROOT, build / "arm"):
            failures.append("arm compile")

    print()
    if failures:
        print("FAILED: " + ", ".join(failures))
        return 1
    print("OK: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
