#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 Takuma Hayashi
#
# This file is part of ZenSim.
#
# This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
# General Public License as published by the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
# implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
# License for more details.
#
# You should have received a copy of the GNU Affero General Public License along with this program. If not, see
# <https://www.gnu.org/licenses/>.


"""Exports a project's SolidCraft designs to URDF and STL, always with the same settings.

    scripts/export_urdf.py samples/drone           all the designs of the project
    scripts/export_urdf.py samples/drone drone     only the named ones

The designs and their settings are in the project's machine/urdf_export.toml, a table for each URDF:

    [drone]                              # -> machine/urdf/drone/drone.urdf and its STL files
    design = "drone_rdd2.solidcraft"     # in machine/
    chord = 1.0                          # optional [mm]: how far a facet may stand off a curved face.
                                         # Without it, SolidCraft's standard (0.02% of each body's size)

It reads the saved file, not the open window: save in SolidCraft first. The design itself is not changed.
The files in machine/urdf/<name>/ are replaced only after the export has succeeded.
Needs solidcraft-cli, which SolidCraft's AppImage installs in ~/.local/bin.
"""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path


def read_settings(machine: Path) -> dict:
    path = machine / "urdf_export.toml"
    if not path.is_file():
        sys.exit(f"{path} not found")
    try:
        settings = tomllib.loads(path.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as e:
        sys.exit(f"{path}: {e}")
    for name, entry in settings.items():
        if not isinstance(entry, dict) or not isinstance(entry.get("design"), str):
            sys.exit(f"{path}: [{name}] needs a design")
        if unknown := entry.keys() - {"design", "chord"}:
            sys.exit(f"{path}: [{name}]: unknown {', '.join(sorted(unknown))}")
        chord = entry.get("chord", 1)
        if type(chord) not in (int, float) or not 0.001 <= chord <= 1000:
            sys.exit(f"{path}: [{name}]: chord must be 0.001 to 1000 mm")
        if not (machine / entry["design"]).is_file():
            sys.exit(f"{path}: [{name}]: {machine / entry['design']} not found")
    return settings


def export(cli: str, machine: Path, name: str, entry: dict) -> None:
    design = machine / entry["design"]
    target = machine / "urdf" / name
    chord = {"chord": entry["chord"]} if "chord" in entry else {}
    print(f"{design} -> {target} ({'chord %g mm' % entry['chord'] if chord else 'standard quality'})", flush=True)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "out"
        out.mkdir()
        # mimic: without it, every <mimic> of the joints is lost
        params = {"path": str(out / f"{name}.urdf"), "mimic": True} | chord
        script = Path(tmp) / "export.json"
        script.write_text(json.dumps([{"command": "file.export_urdf", "params": params}]))
        run = subprocess.run([cli, "run", str(script), "--in", str(design), "--quiet"],
                             capture_output=True, text=True)
        if run.returncode or not (out / f"{name}.urdf").is_file():
            sys.exit(f"{run.stdout}{run.stderr}\nThe export of {design} failed; {target} is unchanged")

        target.mkdir(parents=True, exist_ok=True)
        new = sorted(out.iterdir())
        for old in target.glob(f"{name}-*.stl"):
            if not (out / old.name).exists():
                old.unlink()
                print(f"  removed {old.name} (no longer in the design)")
        for file in new:
            shutil.copyfile(file, target / file.name)
            print(f"  {file.stat().st_size / 1e6:8.2f} MB  {file.name}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Exports a project's SolidCraft designs to URDF and STL.")
    parser.add_argument("project", type=Path, help="the project's folder, e.g. samples/drone")
    parser.add_argument("name", nargs="*", help="the URDFs to export (default: all in urdf_export.toml)")
    args = parser.parse_args()

    machine = args.project.resolve() / "machine"
    settings = read_settings(machine)
    if unknown := set(args.name) - settings.keys():
        parser.error(f"not in {machine / 'urdf_export.toml'}: {', '.join(sorted(unknown))}")
    cli = shutil.which("solidcraft-cli") or shutil.which("solidcraft-cli", path=Path.home() / ".local/bin")
    if not cli:
        sys.exit("solidcraft-cli not found: open SolidCraft once to install it in ~/.local/bin")
    for name in args.name or settings:
        export(cli, machine, name, settings[name])


if __name__ == "__main__":
    main()
