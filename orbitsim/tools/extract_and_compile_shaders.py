#!/usr/bin/env python3
"""
Extracts all 23 GLSL 450 shaders from orbitsim/CMakeLists.txt and compiles them
to Vulkan 1.0-compatible SPIR-V (.spv) directly into the Android APK assets dir.

Usage:
  python3 orbitsim/tools/extract_and_compile_shaders.py \
      --cmake orbitsim/CMakeLists.txt \
      --out android/app/src/main/assets/shaders \
      [--compiler /path/to/glslc]
"""

import argparse
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile

SPIRV_MAGIC = 0x07230203


def find_compiler(explicit_path):
    if explicit_path:
        if os.path.isfile(explicit_path):
            return explicit_path
        raise FileNotFoundError(f"Explicit SPIR-V compiler not found: {explicit_path}")

    # Check Android NDK bundled glslc first (guaranteed on GitHub Actions!)
    ndk_candidates = [
        os.environ.get("ANDROID_NDK_HOME", ""),
        os.environ.get("ANDROID_NDK_ROOT", ""),
        os.environ.get("ANDROID_NDK", ""),
    ]
    android_home = os.environ.get("ANDROID_HOME") or os.environ.get("ANDROID_SDK_ROOT") or ""
    if android_home:
        ndk_dir = os.path.join(android_home, "ndk")
        if os.path.isdir(ndk_dir):
            for ver in sorted(os.listdir(ndk_dir), reverse=True):
                ndk_candidates.append(os.path.join(ndk_dir, ver))

    for base in ndk_candidates:
        if not base:
            continue
        for sub in ("shader-tools/linux-x86_64/glslc", "shader-tools/darwin-x86_64/glslc", "shader-tools/windows-x86_64/glslc.exe"):
            cand = os.path.join(base, sub)
            if os.path.isfile(cand):
                return cand

    for tool in ("glslc", "glslangValidator"):
        found = shutil.which(tool)
        if found:
            return found

    raise RuntimeError("No SPIR-V compiler (glslc or glslangValidator) found in PATH or ANDROID_NDK!")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cmake", default="orbitsim/CMakeLists.txt")
    ap.add_argument("--out", default="android/app/src/main/assets/shaders")
    ap.add_argument("--compiler", default="")
    ap.add_argument("--target-env", default="vulkan1.0")
    args = ap.parse_args()

    with open(args.cmake, "r", encoding="utf-8") as f:
        cm = f.read()

    shaders = re.findall(
        r'file\(WRITE "\$\{SHADER_SRC_DIR\}/([^"]+)" \[=\[\n(.*?)\]=\]\)',
        cm,
        flags=re.S,
    )
    if len(shaders) < 20:
        print(f"ERROR: Expected >=20 shaders in {args.cmake}, found {len(shaders)}", file=sys.stderr)
        sys.exit(1)

    compiler = find_compiler(args.compiler)
    is_glslc = os.path.basename(compiler).lower().startswith("glslc")
    os.makedirs(args.out, exist_ok=True)
    print(f"[Shaders] Extracting & compiling {len(shaders)} GLSL 450 shaders using {compiler} ({args.target_env})")

    with tempfile.TemporaryDirectory() as td:
        for name, src in shaders:
            src_path = os.path.join(td, name)
            spv_path = os.path.join(args.out, f"{name}.spv")
            with open(src_path, "w", encoding="utf-8", newline="\n") as sf:
                sf.write(src)

            if is_glslc:
                cmd = [compiler, f"--target-env={args.target_env}", "-O", src_path, "-o", spv_path]
            else:
                cmd = [compiler, "-V", "--target-env", args.target_env, src_path, "-o", spv_path]

            res = subprocess.run(cmd, capture_output=True, text=True)
            if res.returncode != 0:
                print(f"ERROR compiling {name}:\n{res.stdout}\n{res.stderr}", file=sys.stderr)
                sys.exit(res.returncode)

            with open(spv_path, "rb") as vf:
                hdr = vf.read(4)
            if len(hdr) < 4 or struct.unpack("<I", hdr)[0] != SPIRV_MAGIC:
                print(f"ERROR: Invalid SPIR-V magic in {spv_path}", file=sys.stderr)
                sys.exit(1)

    print(f"[Shaders] OK: All {len(shaders)} SPIR-V binaries written to {args.out}")


if __name__ == "__main__":
    main()
