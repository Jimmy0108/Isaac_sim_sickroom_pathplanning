"""Start the bundled V66 navigation setup on the CustomRobot v3 ward."""

import os
from pathlib import Path
import runpy

import omni.timeline
import omni.usd
from pxr import Usd


LOCAL_DRIVE_GRAPH = "/World/LocalROSDrive"


def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open Ward_CustomRobot_v3.usd first.")
    scene_path = Path(stage.GetRootLayer().realPath)
    if scene_path.name != "Ward_CustomRobot_v3.usd":
        raise RuntimeError("Open Ward_CustomRobot_v3.usd first.")
    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Press Stop before starting the ward navigation setup.")

    # Script Editor can execute a temporary copy of this launcher.
    setup = scene_path.parent / "V66_T35_DualNav_Ward" / "ward_isaac_setup.py"
    if not setup.is_file():
        script_path = globals().get("__file__")
        fallback = Path(script_path).resolve().with_name(setup.name) if script_path else None
        if fallback is None or not fallback.is_file():
            raise FileNotFoundError(f"Ward navigation setup not found at {setup}.")
        setup = fallback

    controller = stage.GetPrimAtPath(LOCAL_DRIVE_GRAPH)
    if not controller:
        raise RuntimeError(f"Missing local ROS drive graph at {LOCAL_DRIVE_GRAPH}")
    was_active = controller.IsActive()
    session = stage.GetSessionLayer()
    session_spec = session.GetPrimAtPath(controller.GetPath())
    saved_active = None
    if session_spec and session_spec.HasInfo("active"):
        saved_active = session_spec.GetInfo("active")
    if was_active:
        with Usd.EditContext(stage, session):
            if not controller.SetActive(False):
                raise RuntimeError("Could not deactivate the local ROS drive graph.")

    previous_folder = os.environ.get("WARD_BUNDLE_DIR")
    os.environ["WARD_BUNDLE_DIR"] = str(setup.parent)
    try:
        runpy.run_path(str(setup), run_name="__main__")
    except Exception:
        if was_active:
            spec = session.GetPrimAtPath(controller.GetPath())
            if saved_active is None:
                spec.ClearInfo("active")
            else:
                spec.SetInfo("active", saved_active)
        raise
    finally:
        if previous_folder is None:
            del os.environ["WARD_BUNDLE_DIR"]
        else:
            os.environ["WARD_BUNDLE_DIR"] = previous_folder


if __name__ == "__main__":
    main()
