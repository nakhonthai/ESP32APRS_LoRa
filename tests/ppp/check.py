"""Check PPP selection in the resolved PlatformIO config and optional build artifacts."""

import argparse
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PATCH = "symlink://lib_extra/PPP"


def check_config():
    if (ROOT / "lib/PPP").exists():
        raise SystemExit("lib/PPP shadows the framework's PPP library")
    raw = subprocess.check_output(["pio", "project", "config", "--json-output"], cwd=ROOT)
    targets = {}
    for section, items in json.loads(raw):
        if not section.startswith("env:"):
            continue
        name = section[4:]
        env = dict(items)
        enabled = "-DPPPOS" in env["build_flags"]
        legacy = "/53.03.13/" in env["platform"]
        if (PATCH in env["lib_deps"]) != (enabled and legacy):
            raise SystemExit(f"{name}: only PPP on Arduino 3.1.3 should use {PATCH}")
        if enabled and not legacy and "/55.03.36/" not in env["platform"]:
            raise SystemExit(f"{name}: check the PPP API and teardown order before changing platform")
        targets[name] = ("lib_extra/PPP" if legacy else "libraries/PPP") if enabled else None
    if not any(targets.values()):
        raise SystemExit("No PPP targets found")
    print(f"Checked {len(targets)} environments, {sum(map(bool, targets.values()))} with PPP")
    return targets


def check_build(folder, expected):
    # PlatformIO can discover PPP even when the C++ preprocessor excludes it.
    # Inspect the compiler dependencies and the linked application instead.
    if not (folder / "firmware.elf").is_file():
        raise SystemExit(f"Build {folder.name} first (missing firmware.elf in {folder})")
    for unit in ("main", "webservice"):
        dep = (folder / "src" / f"{unit}.cpp.d").read_text().replace("\\", "/")
        if expected:
            if f"{expected}/src/PPP.h" not in dep:
                raise SystemExit(f"{folder.name}: {unit}.cpp did not use {expected}")
        elif "/PPP/src/PPP.h" in dep:
            raise SystemExit(f"{folder.name}: unexpected PPP header")
    if expected:
        sources = list(folder.glob("lib*/PPP/PPP.cpp.d"))
        if len(sources) != 1 or f"{expected}/src/PPP.cpp" not in sources[0].read_text().replace("\\", "/"):
            raise SystemExit(f"{folder.name}: expected one PPP implementation from {expected}")
    with (folder / "firmware.map").open(errors="replace") as linker_map:
        # Look for an address, not a section listed under discarded input.
        # The RISC-V map demangles names, while Xtensa keeps the ABI spelling.
        linked = any(
            line.lstrip().startswith("0x")
            and ("PPPClass::begin(" in line or "_ZN8PPPClass5beginE" in line)
            for line in linker_map
        )
    if linked != bool(expected):
        raise SystemExit(f"{folder.name}: unexpected PPP link result")
    print(f"{folder.name}: {expected or 'PPP disabled'} OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("environments", nargs="*", help="Already built environments to check")
    parser.add_argument("--build-dir", type=Path, default=ROOT / ".pio/build")
    args = parser.parse_args()
    targets = check_config()
    for name in args.environments:
        if name not in targets:
            parser.error(f"Unknown environment: {name}")
        check_build(args.build_dir / name, targets[name])
