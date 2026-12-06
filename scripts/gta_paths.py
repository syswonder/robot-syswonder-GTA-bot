"""Resolve optional dependencies from environment variables or installed packages."""
import os
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "gta-robonix"


def services_dir():
    if os.getenv("GTA_SERVICES_DIR"):
        return Path(os.environ["GTA_SERVICES_DIR"]).expanduser().resolve()
    bundled = ROOT / "services"
    return bundled if bundled.is_dir() else CONFIG / "services"


def steam_apps():
    if os.getenv("STEAM_APPS"):
        yield Path(os.environ["STEAM_APPS"]).expanduser().resolve()
        return
    steam = Path.home() / ".steam" / "steam" / "steamapps"
    yield steam
    libraries = steam / "libraryfolders.vdf"
    if libraries.is_file():
        for path in re.findall(r'"path"\s+"([^"]+)"', libraries.read_text(errors="replace")):
            yield Path(path) / "steamapps"


def game_dir():
    if os.getenv("GAME_DIR"):
        return Path(os.environ["GAME_DIR"]).expanduser().resolve()
    for apps in steam_apps():
        game = apps / "common" / "Grand Theft Auto V"
        if (game / "GTA5.exe").is_file():
            return game.resolve()
    raise SystemExit("GTA V Legacy not found. Set GAME_DIR to the folder containing GTA5.exe.")
