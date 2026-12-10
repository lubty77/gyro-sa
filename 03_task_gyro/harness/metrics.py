#!/usr/bin/env python3
"""Report code-size, stack-copy, and runtime metrics for TASK_GYRO."""
import os
import re
import subprocess
import sys

BUILD_DIR = sys.argv[1] if len(sys.argv) > 1 else "build"
REF_C = "ref/ref_gyro.c"
HEPT_C = os.path.join(BUILD_DIR, "gyro_c/gyro.c")
REF_O = os.path.join(BUILD_DIR, "ref_gyro.o")
HEPT_O = os.path.join(BUILD_DIR, "gyro.o")
BIN = os.path.join(BUILD_DIR, "gyro_sil")

def count_loc(path):
    with open(path) as f:
        return sum(
            1
            for line in f
            if line.strip()
            and not line.strip().startswith("//")
            and not line.strip().startswith("/*")
            and not line.strip().startswith("*")
        )

def get_text_size(obj_path):
    out = subprocess.check_output(["size", obj_path], text=True).splitlines()
    if len(out) >= 2:
        parts = out[1].split()
        if parts:
            return int(parts[0])
    return 0

def count_generated_locals_and_copies(c_path):
    txt = open(c_path).read()
    struct_locals = len(re.findall(r"^\s+Gyro_types__\w+\s+\w+", txt, flags=re.M))
    memcpy_calls = len(re.findall(r"\bmemcpy\b", txt))
    return struct_locals, memcpy_calls

print("======================================================================")
print("  TASK_GYRO — Performance & Code-Generation Metrics")
print("======================================================================")
print("  Non-comment C Lines of Code (LOC):")
print(f"    C Reference (`ref_gyro.c`)     : {count_loc(REF_C):4d} LOC")
print(f"    Generated C (`gyro.c`)         : {count_loc(HEPT_C):4d} LOC")
print()
print("  Compiled Object Code Size (`.text` section @ -O2):")
print(f"    C Reference (`ref_gyro.o`)     : {get_text_size(REF_O):4d} B")
print(f"    Generated C (`gyro.o`)         : {get_text_size(HEPT_O):4d} B")

locals_cnt, memcpy_cnt = count_generated_locals_and_copies(HEPT_C)
print()
print("  Classical Value-Mode Codegen Characteristics (`gyro.c`):")
print(f"    Local struct temporaries       : {locals_cnt:4d}")
print(f"    Explicit `memcpy` calls        : {memcpy_cnt:4d}")
print()
subprocess.check_call([BIN, "--bench"])
print("======================================================================")
