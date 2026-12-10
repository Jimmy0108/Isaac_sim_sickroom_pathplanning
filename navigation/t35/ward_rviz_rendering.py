"""Prepare the ward RViz environment with explicit map texture bindings."""

import argparse
import os
from pathlib import Path
import shutil


def rviz_environment(env, run_dir):
    """Return a process-local RViz environment without editing the ROS install."""
    from ament_index_python.packages import get_package_share_path

    original = get_package_share_path("rviz_rendering") / "ogre_media"
    materials = original / "materials" / "glsl120"
    vertex = "indexed_8bit_image.vert"
    fragment = "indexed_8bit_image.frag"
    vertex_text = (materials / vertex).read_text(encoding="utf-8")
    fragment_text = (materials / fragment).read_text(encoding="utf-8")
    expected = ("uniform sampler2D eight_bit_image;", "uniform sampler1D palette;")
    if not vertex_text.startswith("#version 120") or not fragment_text.startswith("#version 120"):
        return dict(env)
    if not all(fragment_text.count(declaration) == 1 for declaration in expected):
        return dict(env)

    prefix = Path(run_dir).resolve() / "rviz_rendering_overlay"
    share = prefix / "share"
    overlay_media = share / "rviz_rendering" / "ogre_media"
    overlay_materials = overlay_media / "materials" / "glsl120"
    marker = share / "ament_index" / "resource_index" / "packages" / "rviz_rendering"
    if not marker.is_file():
        ignored = shutil.ignore_patterns(vertex, fragment)
        shutil.copytree(original, overlay_media, dirs_exist_ok=True, ignore=ignored)
        version = "#version 420 compatibility"
        (overlay_materials / vertex).write_text(vertex_text.replace("#version 120", version, 1), encoding="utf-8")
        updated = fragment_text.replace("#version 120", version, 1)
        for unit, declaration in enumerate(expected):
            updated = updated.replace(declaration, f"layout(binding = {unit}) {declaration}", 1)
        (overlay_materials / fragment).write_text(updated, encoding="utf-8")
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()

    result = dict(env)
    original_prefixes = result.get("AMENT_PREFIX_PATH")
    result["AMENT_PREFIX_PATH"] = os.pathsep.join(filter(None, (str(prefix), original_prefixes)))
    if result.get("DISPLAY"):
        result.setdefault("QT_QPA_PLATFORM", "xcb")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    if not arguments.command:
        parser.error("an RViz command is required")
    environment = rviz_environment(os.environ, arguments.run_dir)
    os.execvpe(arguments.command[0], arguments.command, environment)


if __name__ == "__main__":
    main()
