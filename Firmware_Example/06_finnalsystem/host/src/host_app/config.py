"""源码和 Windows 便携版共用的采集记录目录。"""
import sys
from pathlib import Path

OUTPUT_DIR = (
    Path(sys.executable).resolve().parent / "records"
    if getattr(sys, "frozen", False)
    else Path(__file__).resolve().parents[2] / "output" / "records"
)
