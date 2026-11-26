"""Locate optional CAD inputs independently of the process working directory.

HEAVY_ARM_CAD_DIR may point to the directory containing the SLDASM and its parts.
The default matches <workspace>/27sw_11.25/27重装机械臂11.25.
"""
from pathlib import Path
import os

CAD_DIR = Path(os.environ.get(
    'HEAVY_ARM_CAD_DIR',
    str(Path(__file__).resolve().parents[4] / '27sw_11.25' / '27重装机械臂11.25'),
)).expanduser().resolve()
ASSEMBLY_PATH = CAD_DIR / '11.25-整车-27重装-机械臂.SLDASM'
