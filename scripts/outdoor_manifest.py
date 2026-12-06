"""Prepare a private Robonix manifest without modifying the source checkout."""
import hashlib
import os
from pathlib import Path
import shutil
import sys

import yaml

from gta_paths import ROOT, services_dir


def prepare():
    source = ROOT / "outdoor"
    key = hashlib.sha256(os.fsencode(source)).hexdigest()[:16]
    state = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state")
    target = state / "gta-robonix" / key / "robonix_manifest.yaml"
    if sys.argv[1] == "down":
        return target
    deploy = yaml.safe_load((source / "robonix_manifest.yaml").read_text())
    soma = deploy["system"]["soma"]
    soma["robot_yaml"] = str((source / soma["robot_yaml"]).resolve())
    for item in deploy["primitive"]:
        item["path"] = str((source / item["path"]).resolve())
    for item in deploy["service"]:
        package = services_dir() / Path(item["path"]).name
        if not (package / "package_manifest.yaml").is_file():
            raise SystemExit(f"Missing {package.name}. Set GTA_SERVICES_DIR to the service collection.")
        item["path"] = str(package.resolve())
        config = item["config"]
        for field in ("params_file", "bt_xml_file"):
            if field in config:
                config[field] = str(source / config[field])
        if item["name"] == "campus_nav":
            maps = Path(os.environ.get("GTA_MAP_DIR") or target.parent / "maps").expanduser().resolve()
            maps.mkdir(parents=True, exist_ok=True)
            route = maps / config["map_file"]
            if not route.exists():
                shutil.copyfile(source / "maps" / route.name, route)
            config["map_dir"] = str(maps)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(yaml.safe_dump(deploy, sort_keys=False))
    return target


if __name__ == "__main__":
    os.umask(0o077)
    print(prepare())
