#!/usr/bin/env python3
"""Check the packaged locationd_llk loader path on an offline AArch64 test host."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / "sunnypilot/selfdrive/locationd"
lib = Path("models/generated/liblive.so")
with tempfile.TemporaryDirectory(prefix="edge-location-") as tmp:
  dest = Path(tmp).resolve()
  (dest / lib.parent).mkdir(parents=True)
  shutil.copy2(root / lib, dest / lib)
  shutil.copy2(root / "locationd", dest / "locationd")
  output = subprocess.check_output(["ldd", "-r", str(dest / "locationd")], cwd="/",
                                   env={"PATH": "/usr/bin:/bin"}, stderr=subprocess.STDOUT, text=True)
  if f"liblive.so => {dest / lib} " not in output or "not found" in output or "undefined symbol" in output:
    raise SystemExit(output)
  print("locationd_llk relocation OK")
