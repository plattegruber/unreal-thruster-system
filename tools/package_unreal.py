#!/usr/bin/env python3
"""Put together a self-contained Unreal plugin.

    python3 tools/package_unreal.py <YourProject>/Plugins

writes <YourProject>/Plugins/Jetselect, with the core library copied into the JetselectCore
module. Run it again to update. Needs Python 3.8 or newer. The core is never copied by hand and never edited there.
"""

import argparse
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
MARKER = ".packaged-by-jetselect"

# The library knows nothing of Unreal, but there its export macro expands to DLLEXPORT and
# DLLIMPORT, which Unreal defines in this header. Everything in the library includes config.h.
CONFIG_LINE = "#pragma once\n"
CONFIG_ADDITION = CONFIG_LINE + """
// Added by tools/package_unreal.py.
#include "HAL/Platform.h"
"""


def core_files():
    headers = sorted((REPO / "core/include/jetselect").glob("*.h"))
    sources = sorted((REPO / "core/src").glob("*.cpp"))
    internal = sorted((REPO / "core/src").glob("*.h"))
    if not headers or not sources:
        sys.exit(f"No core library found under {REPO / 'core'}")
    return headers, sources, internal


def write(path: Path, text: str):
    # Path.write_text only learned about newline in Python 3.10.
    with open(path, "w", encoding="utf-8", newline="\n") as file:
        file.write(text)


def package(plugins: Path) -> Path:
    headers, sources, internal = core_files()
    config = (REPO / "core/include/jetselect/config.h").read_text(encoding="utf-8")
    if config.count(CONFIG_LINE) != 1:
        sys.exit("core/include/jetselect/config.h no longer has a single #pragma once line")

    target = plugins / "Jetselect"
    if target.exists():
        if not (target / MARKER).exists():
            sys.exit(f"{target} exists but was not made by this script. Move it away first.")
        # Keep Binaries and Intermediate, so that rebuilding is quick.
        shutil.rmtree(target / "Source", ignore_errors=True)
    # First, so that running it again repairs whatever an interrupted run leaves behind.
    target.mkdir(parents=True, exist_ok=True)
    write(target / MARKER, "Made by tools/package_unreal.py, which may overwrite it.\n")
    shutil.copytree(
        REPO / "unreal/Jetselect",
        target,
        dirs_exist_ok=True,
        ignore=shutil.ignore_patterns("Binaries", "Intermediate"),
    )

    core = target / "Source/JetselectCore"
    public = core / "Public/jetselect"
    private = core / "Private/Core"
    public.mkdir(parents=True)
    private.mkdir(parents=True)
    for header in headers:
        shutil.copy(header, public)
    for file in sources + internal:
        shutil.copy(file, private)

    write(public / "config.h", config.replace(CONFIG_LINE, CONFIG_ADDITION))

    if (REPO / "LICENSE").exists():
        shutil.copy(REPO / "LICENSE", target)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path, help="where to put the Jetselect folder, usually <YourProject>/Plugins")
    target = package(parser.parse_args().output)
    print(f"Wrote {target}")


if __name__ == "__main__":
    main()
