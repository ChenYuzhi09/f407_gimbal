#!/usr/bin/env python3
"""根据板级 CMake 编译清单同步 Keil 文件列表、宏和头文件路径。"""
import json
import os
import re
import shlex
import sys

BOARDS = {
    "f407_gimbal": (
        "f407_framework",
        "startup_stm32f407xx.s",
        ("CubeMX/Middlewares/ST/ARM/DSP/Lib/arm_cortexM4lf_math.lib",),
    ),
    "h723_chassis": ("h723_framework", "startup_stm32h723xx.s", ()),
}

GCC_ONLY = {"syscalls.c", "sysmem.c"}
HEADER_SUFFIXES = {".h", ".hpp", ".hh", ".hxx"}

# (Keil 分组名, 路径前缀)，显示顺序按列表，归属按最长路径前缀匹配。
GROUPS = [
    ("App", "User/App/"),
    ("Task", "User/App/Task/"),
    ("Module", "User/App/Module/"),
    ("Device", "User/Device/"),
    ("Bsp", "User/Bsp/"),
    ("Algorithm", "User/Algorithm/"),
    ("CubeMX", "CubeMX/Core/"),
    ("CubeMX", "CubeMX/USB_DEVICE/"),
    ("Drivers", "CubeMX/Drivers/"),
    ("Middlewares", "CubeMX/Middlewares/"),
]


def group_for_path(rel):
    for name, prefix in sorted(GROUPS, key=lambda item: len(item[1]), reverse=True):
        if rel.startswith(prefix):
            return name
    return None


def keil_path(abs_path, mdk):
    return os.path.relpath(abs_path, mdk).replace("/", "\\")


def load(board_dir, mdk, startup, libraries):
    compile_db = os.path.join(board_dir, "CubeMX", "build", "Debug", "compile_commands.json")
    if not os.path.exists(compile_db):
        sys.exit(f"缺少 {compile_db}：先在 CubeMX/ 里运行 cmake --preset Debug")
    groups = {name: [] for name, _ in GROUPS}
    defines, includes = [], []
    for entry in json.load(open(compile_db, encoding="utf-8")):
        src = os.path.normpath(entry["file"])
        rel = os.path.relpath(src, board_dir).replace("\\", "/")
        args = shlex.split(entry["command"].replace("\\", "/"))
        for i, a in enumerate(args):
            if a.startswith("-D") and a[2:] not in defines:
                defines.append(a[2:])
            elif a.startswith("-I"):
                d = keil_path(os.path.normpath(a[2:] or args[i + 1]), mdk)
                if d not in includes:
                    includes.append(d)
        if os.path.basename(rel) in GCC_ONLY or rel.endswith((".s", ".S")):
            continue
        name = group_for_path(rel)
        if name is None:
            sys.exit(f"{rel} 不属于任何 Keil 分组，在 GROUPS 里加一行")
        groups[name].append(src)
    # compile_commands.json 只记录编译单元，不含 config.h 等头文件。
    # 收集自主维护模块的全部头文件，包括尚未被源码引用的接口。
    for _, prefix in GROUPS:
        if not prefix.startswith("User/"):
            continue
        for directory, _, filenames in os.walk(os.path.join(board_dir, prefix)):
            for filename in filenames:
                if os.path.splitext(filename)[1].lower() in HEADER_SUFFIXES:
                    header = os.path.normpath(os.path.join(directory, filename))
                    rel = os.path.relpath(header, board_dir).replace("\\", "/")
                    name = group_for_path(rel)
                    if header not in groups[name]:
                        groups[name].append(header)
    groups["Drivers"].extend(os.path.normpath(os.path.join(board_dir, lib)) for lib in libraries)
    groups["CubeMX"].insert(0, startup)
    return groups, defines, includes


def groups_xml(groups, mdk, startup):
    out = ["      <Groups>\n"]
    for name in dict.fromkeys(n for n, _ in GROUPS):
        out.append(f"        <Group>\n          <GroupName>{name}</GroupName>\n          <Files>\n")
        files = groups[name]
        first = [f for f in files if f == startup or (name == "App" and os.path.basename(f) == "config.h")]
        for f in first + sorted(f for f in files if f not in first):
            suffix = os.path.splitext(f)[1].lower()
            ftype = 5 if suffix in HEADER_SUFFIXES else 2 if suffix == ".s" else 4 if suffix == ".lib" else 1
            out.append("            <File>\n"
                       f"              <FileName>{os.path.basename(f)}</FileName>\n"
                       f"              <FileType>{ftype}</FileType>\n"
                       f"              <FilePath>{keil_path(f, mdk)}</FilePath>\n"
                       "            </File>\n")
        out.append("          </Files>\n        </Group>\n")
    out.append("      </Groups>")
    return "".join(out)


def render(text, groups, defines, includes, mdk, startup):
    text = re.sub(r"      <Groups>.*?      </Groups>", lambda _: groups_xml(groups, mdk, startup), text, flags=re.S)
    # 第一个 <Cads> 里的 VariousControls 是 C 编译选项
    def cads(m):
        block = m.group(0)
        # 替换内容里有 Windows 路径的反斜杠，用函数返回，避免被 re 当成转义
        block = re.sub(r"<Define>.*?</Define>", lambda _: f"<Define>{','.join(defines)}</Define>", block, count=1)
        block = re.sub(r"<IncludePath>.*?</IncludePath>",
                       lambda _: f"<IncludePath>{';'.join(includes)}</IncludePath>", block, count=1)
        return block
    return re.sub(r"<Cads>.*?</Cads>", cads, text, count=1, flags=re.S)


# 2026-12-02 根据板级目录选择启动文件、工程文件和额外库。
def main(board_dir):
    board = os.path.basename(board_dir)
    project_name, startup_name, libraries = BOARDS[board]
    mdk = os.path.join(board_dir, "MDK-ARM")
    startup = os.path.join(mdk, startup_name)
    project = os.path.join(mdk, f"{project_name}.uvprojx")
    check = "--check" in sys.argv
    groups, defines, includes = load(board_dir, mdk, startup, libraries)
    old = open(project, encoding="utf-8").read()
    new = render(old, groups, defines, includes, mdk, startup)
    if check:
        if new != old:
            print("Keil 工程不是最新的：运行 python tools/keil_sync.py")
            return 1
        print("Keil 工程是最新的")
        return 0
    if new != old:
        open(project, "w", encoding="utf-8", newline="\r\n").write(new)
    n = sum(len(v) for v in groups.values())
    print(f"已更新 {os.path.relpath(project, board_dir)}：{n} 个文件，{len(defines)} 个宏，{len(includes)} 个头文件路径")
    return 0
