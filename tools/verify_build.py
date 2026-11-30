#!/usr/bin/env python3
"""直接调用 arm-none-eabi-gcc 的构建校验脚本（不依赖 make 的 shell）。"""
import argparse
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")
GCC = os.environ.get("GCC", "arm-none-eabi-gcc")


def read_makefile_value(name):
    with open(os.path.join(ROOT, "Makefile"), "r", encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()
    out, collecting = [], False
    for line in lines:
        s = line.strip()
        if not collecting:
            if s.startswith(name) and "=" in s:
                v = s.split("=", 1)[1].strip()
                collecting = True
                if v:
                    out.append(v)
                if not s.endswith("\\"):
                    break
        else:
            out.append(s)
            if not s.endswith("\\"):
                break
    items = []
    for chunk in out:
        for token in chunk.rstrip("\\").split():
            items.append(token)
    return items


def run(cmd, log_name):
    log_path = os.path.join(BUILD, log_name)
    with open(log_path, "w", encoding="utf-8", errors="replace") as log:
        p = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    with open(log_path, "r", encoding="utf-8", errors="replace") as log:
        return p.returncode, log.read()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=8)
    args = ap.parse_args()

    srcs = read_makefile_value("C_SOURCES")
    asms = read_makefile_value("ASM_SOURCES")
    incs = read_makefile_value("C_INCLUDES")
    defs = read_makefile_value("C_DEFS")
    if not srcs:
        print("cannot parse C_SOURCES", file=sys.stderr)
        return 1

    os.makedirs(BUILD, exist_ok=True)
    base = (["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard"]
            + defs + incs + ["-Og", "-Wall", "-fdata-sections", "-ffunction-sections"])

    def obj_of(s):
        return os.path.join(BUILD, os.path.basename(s).rsplit(".", 1)[0] + ".o")

    failed = 0
    objs = []

    def build_one(src):
        log = "cc_" + os.path.basename(src).replace(".", "_") + ".log"
        return src, obj_of(src), *run([GCC, "-c"] + base + [src, "-o", obj_of(src)], log)

    print(f"compile {len(srcs)} C files ...")
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for fut in as_completed([pool.submit(build_one, s) for s in srcs]):
            src, obj, code, out = fut.result()
            if code:
                failed += 1
                print(f"\n=== FAILED: {src} ===\n{out[-3000:]}")
            else:
                objs.append(obj)

    for src in asms:
        obj = obj_of(src)
        code, out = run([GCC, "-x", "assembler-with-cpp", "-c"] + base + [src, "-o", obj],
                        "as_" + os.path.basename(src) + ".log")
        if code:
            failed += 1
            print(f"\n=== FAILED ASM: {src} ===\n{out[-3000:]}")
        else:
            objs.append(obj)

    if failed:
        print(f"\n{failed} file(s) failed")
        return 1

    elf = os.path.join(BUILD, "robot.elf")
    link = ([GCC] + objs + ["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16",
            "-mfloat-abi=hard", "-specs=nano.specs", "-TSTM32H723VGTx_FLASH.ld",
            "-LDrivers/CMSIS/DSP/Lib/GCC", "-lc", "-lm", "-lnosys",
            "-larm_cortexM7lfdp_math", "-Wl,--gc-sections",
            "-Wl,-Map=" + os.path.join(BUILD, "robot.map"), "-o", elf])
    code, out = run(link, "link.log")
    if code:
        print("=== LINK FAILED ===\n" + out[-6000:])
        return 1

    print("=== LINK OK ===")
    size = shutil.which("arm-none-eabi-size")
    if size:
        with open(os.path.join(BUILD, "size.log"), "w") as f:
            subprocess.run([size, elf], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT)
        with open(os.path.join(BUILD, "size.log")) as f:
            print(f.read())
    return 0


if __name__ == "__main__":
    sys.exit(main())
