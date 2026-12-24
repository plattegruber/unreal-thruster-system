"""Checks what tools/package_unreal.py leaves behind when it is run again. Takes its path."""

import subprocess
import sys
import tempfile
from pathlib import Path


def limit_after(plugins, *options):
    subprocess.run([sys.executable, sys.argv[1], plugins, *options], check=True)
    rules = Path(plugins, "Jetselect/Source/JetselectCore/JetselectCore.Build.cs").read_text(encoding="utf-8")
    return rules.split("JETSELECT_MAX_THRUSTERS=")[1].split('"')[0]


with tempfile.TemporaryDirectory() as plugins:
    results = [
        limit_after(plugins),
        limit_after(plugins, "--max-thrusters", "200"),
        limit_after(plugins),
        limit_after(plugins, "--max-thrusters", "64"),
    ]
if results != ["128", "200", "200", "64"]:
    sys.exit(f"unexpected thruster limits: {results}")
