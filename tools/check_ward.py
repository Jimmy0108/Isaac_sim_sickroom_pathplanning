"""Check Ward V7 sources offline. Optionally verify both downloaded deployment ZIPs."""
import argparse
import ast
import hashlib
import json
import re
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
WARD = ROOT / "docs/ward-v7"
SIM = ROOT / "navigation/isaac_ward/V66_T35_DualNav_Ward"
T35 = ROOT / "navigation/t35"


def check_links():
    pages = [ROOT / name for name in ("README.md", "CONTRIBUTING.md", "CHANGELOG.md",
                                     "docs/V66_BASELINE.md")]
    pages.extend(WARD.glob("*.md"))
    for page in pages:
        text = page.read_text(encoding="utf-8")
        for url in re.findall(r'\]\(([^)]+)\)|(?:src|href)="([^"]+)"', text):
            ref = urlsplit(url[0] or url[1])
            if ref.scheme or ref.netloc or not ref.path:
                continue
            target = (page.parent / unquote(ref.path)).resolve()
            if not target.is_relative_to(ROOT) or not target.exists():
                raise ValueError(f"{page.name}: invalid path {ref.path}")
    print(f"PASS local paths in {len(pages)} pages")


def constants(path, keys):
    tree = ast.parse(path.read_text(encoding="utf-8-sig"))
    return {node.targets[0].id: ast.literal_eval(node.value) for node in tree.body
            if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id in keys}


def check_sources():
    for folder in (T35, SIM.parent):
        for file in folder.rglob("*.py"):
            compile(file.read_bytes(), str(file), "exec")
    for path in (SIM / "start_customrobot_navigation.py", SIM / "ward_isaac_setup.py",
                 SIM / "ward_isaac_runtime.py", T35 / "t35_start.py"):
        if not path.is_file():
            raise FileNotFoundError(path)
    keys = {"PORT", "CHUNK", "MAX_CHUNKS", "PATH_PREVIEW", "MODES"}
    left, right = (constants(p / "ward_relay.py", keys) for p in (SIM, T35))
    if left.keys() != keys or left != right or left["PORT"] != 17662:
        raise ValueError("Ward V7 relay constants differ or the documented UDP port changed")
    hz = constants(SIM.parent / "ward_stabilize_casters.py", {"PHYSICS_HZ"})
    if hz.get("PHYSICS_HZ") != 180:
        raise ValueError("Check the documented Ward V7 physics setting")
    a = json.loads((SIM / "ward_vehicle_profile.json").read_bytes())
    b = json.loads((T35 / "ward_vehicle_profile.customrobot_v3.json").read_bytes())
    if a != b or a.get("scene_id") != "V7_sickroom":
        raise ValueError("Ward V7 vehicle profiles are inconsistent")
    print("PASS Python syntax, entry points, relay settings, physics setting and profiles")


def check_assets(downloads):
    manifest = json.loads((WARD / "RELEASE_ASSETS.json").read_bytes())
    assets = {}
    for item in manifest["assets"]:
        name = item["name"]
        if (not re.fullmatch(r"[\w.-]+\.(zip|mp4)", name) or name in assets
                or not re.fullmatch(r"[0-9a-f]{64}", item["sha256"]) or item["size"] <= 0):
            raise ValueError(f"Invalid or duplicate asset: {name}")
        assets[name] = item
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    for name in ("ward-v7-isaac-20261210.zip", "ward-v7-t35-20261210.zip",
                 "ward-navigation-demo-20261210.mp4"):
        item = assets[name]
        if f"/releases/download/{manifest['release']}/{name}" not in readme:
            raise ValueError(f"Missing release link: {name}")
        if downloads is not None and name.endswith(".zip"):
            file = downloads / name
            digest = hashlib.sha256()
            with file.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(block)
            if file.stat().st_size != item["size"] or digest.hexdigest() != item["sha256"]:
                raise ValueError(f"Release checksum or size mismatch: {file}")
            print(f"PASS size and SHA-256: {name}")
    print(f"PASS manifest for {len(assets)} assets and three README release links")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--downloads", type=Path, help="Directory containing both Ward V7 ZIPs")
    args = parser.parse_args()
    check_links()
    check_sources()
    check_assets(args.downloads)
