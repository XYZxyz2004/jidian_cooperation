"""用当前 Windows x64 Python 环境构建 XY 工作台。运行 python tools/build_final.py。"""

import os
import platform
import shutil
import struct
import subprocess
import sys
import tempfile
from importlib import metadata
from pathlib import Path


HOST = Path(__file__).resolve().parents[1]
SRC = HOST / "src"
INK = SRC / "host_app" / "ink"
LICENSES = HOST / "tools" / "portable" / "licenses"
DOC_DIR = HOST.parent / "docs"
DOCS = ("最终版使用说明.md", "上下位机系统架构与状态机设计说明.md")
NAME = "XY工作台"
OUTPUT = HOST / "output"
RELEASE = OUTPUT / f"{NAME}-Windows-x64"


def make_icon(path):
    """用现有 SVG 生成包含多种尺寸的 Windows 图标。"""
    from PySide6.QtCore import QBuffer, QIODevice, Qt
    from PySide6.QtGui import QImage, QPainter
    from PySide6.QtSvg import QSvgRenderer

    svg = (INK / "icons" / "move.svg").read_bytes()
    renderer = QSvgRenderer(svg.replace(b"currentColor", b"#2359dc"))
    if not renderer.isValid():
        raise ValueError("无法读取 move.svg")
    sizes = (16, 24, 32, 48, 64, 128, 256)
    header = bytearray(struct.pack("<HHH", 0, 1, len(sizes)))
    images = bytearray()
    for size in sizes:
        img = QImage(size, size, QImage.Format_ARGB32)
        img.fill(Qt.transparent)
        with QPainter(img) as painter:
            renderer.render(painter)
        buf = QBuffer()
        buf.open(QIODevice.WriteOnly)
        if not img.save(buf, "PNG"):
            raise RuntimeError("无法生成程序图标")
        offset = 6 + 16 * len(sizes) + len(images)
        header += struct.pack(
            "<BBBBHHII", size % 256, size % 256, 0, 0, 1, 32, buf.size(), offset
        )
        images += bytes(buf.data())
    path.write_bytes(header + images)


def prepare(build):
    if (
        sys.platform != "win32"
        or platform.machine().lower() not in ("amd64", "x86_64")
        or struct.calcsize("P") != 8
    ):
        raise SystemExit("请使用 Windows x64 和 64 位 Python 构建")
    sys.dont_write_bytecode = True
    for key in ("TEMP", "TMP", "TMPDIR"):
        os.environ[key] = str(build)
    os.environ["PYINSTALLER_CONFIG_DIR"] = str(build / "cache")
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    os.environ.pop("PYTHONPATH", None)
    print("Python", platform.python_version(), sys.executable)
    for package in ("PySide6-Essentials", "shiboken6", "numpy", "pyserial", "PyInstaller"):
        print(package, metadata.version(package), flush=True)
    for path in (
        SRC / "main.py",
        INK / "LICENSE",
        INK / "icons" / "LICENSE",
        LICENSES / "SOURCES.txt",
        LICENSES / "GPL-3.0-only.txt",
        LICENSES / "LGPL-3.0-only.txt",
        LICENSES / f"pyserial-{metadata.version('pyserial')}-LICENSE.txt",
        Path(sys.base_prefix) / "LICENSE.txt",
        *(DOC_DIR / name for name in DOCS),
    ):
        if not path.is_file():
            raise FileNotFoundError(path)
    make_icon(build / "app.ico")


def freeze(build):
    # 仅对临时目录使用 --noconfirm，避免重建时清空发布目录中的采集记录。
    subprocess.run(
        [
            sys.executable, "-B", "-X", "utf8", "-m", "PyInstaller",
            "--noconfirm", "--clean", "--onedir", "--windowed", "--noupx",
            "--name", NAME,
            "--icon", str(build / "app.ico"),
            "--specpath", str(build),
            "--workpath", str(build / "work"),
            "--distpath", str(build / "dist"),
            "--paths", str(SRC),
            "--add-data", f"{INK / 'icons'}:host_app/ink/icons",
            "--add-data", f"{INK / 'LICENSE'}:host_app/ink",
            "--hidden-import", "serial.tools.list_ports_windows",
            "--hidden-import", "serial.serialwin32",
            str(SRC / "main.py"),
        ],
        cwd=build,
        check=True,
    )


def add_licenses(internal):
    target = internal / "licenses"
    shutil.copytree(LICENSES, target, dirs_exist_ok=True)
    shutil.copy2(Path(sys.base_prefix) / "LICENSE.txt", target / "Python.txt")
    sources = target / "SOURCES.txt"
    sources.write_text(
        sources.read_text(encoding="utf-8").format(
            python=platform.python_version(),
            pyside=metadata.version("PySide6-Essentials"),
            numpy=metadata.version("numpy"),
            pyinstaller=metadata.version("PyInstaller"),
        ),
        encoding="utf-8",
    )
    for name in ("numpy", "PyInstaller"):
        dist = metadata.distribution(name)
        for item in dist.files or ():
            if item.parts[0].endswith(".dist-info") and item.parts[1:2] == ("licenses",):
                dest = target / name / Path(*item.parts[2:])
                if name == "PyInstaller" and item.name == "COPYING.txt":
                    dest = target / "PyInstaller.txt"
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(dist.locate_file(item), dest)


def publish(staging):
    internal = staging / "_internal"
    qt = metadata.distribution("PySide6-Essentials").locate_file("PySide6")
    for name in ("msvcp140", "msvcp140_1", "msvcp140_2", "vcruntime140", "vcruntime140_1"):
        dll = f"{name}.dll"
        if not (internal / dll).is_file():
            shutil.copy2(qt / dll, internal / dll)
    add_licenses(internal)
    (staging / "docs").mkdir(exist_ok=True)
    for name in DOCS:
        shutil.copy2(DOC_DIR / name, staging / "docs" / name)

    for pattern in (
        "python3.dll",
        "python3??.dll",
        "PySide6/plugins/platforms/qwindows.dll",
        "PySide6/Qt6Svg.dll",
        "numpy.libs/*openblas*.dll",
        "host_app/ink/icons/move.svg",
        "host_app/ink/icons/LICENSE",
        "host_app/ink/LICENSE",
        "licenses/numpy/LICENSE.txt",
        "licenses/PyInstaller.txt",
    ):
        if not any(internal.glob(pattern)):
            raise RuntimeError(f"便携包缺少 {pattern}")
    if not (staging / f"{NAME}.exe").is_file():
        raise RuntimeError("未生成 XY 工作台主程序")
    if RELEASE.exists():
        shutil.copytree(staging, RELEASE, dirs_exist_ok=True)
    else:
        staging.rename(RELEASE)
    print(RELEASE / f"{NAME}.exe")


if __name__ == "__main__":
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUTPUT, prefix="_build-") as tmp:
        build = Path(tmp)
        prepare(build)
        freeze(build)
        publish(build / "dist" / NAME)
