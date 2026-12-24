"""Run once while stopped. Observe only. No commands to wheels or arms."""
import builtins
import csv
import math
from datetime import datetime
from pathlib import Path

import omni.physx
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from pxr import PhysxSchema, Sdf, Usd, UsdShade

CHASSIS = "/World/AGV_configured_v66/TZAGV_B02_vendor_v4/TZAGV_B02_root"
TURRET = "/World/AGV_configured_v66/CustomRobot_v3/Geometry/world/base_link/turret_link"
BODIES = [CHASSIS + "/base_link", TURRET + "/neck_link/head",
          TURRET + "/lift_left_link", TURRET + "/lift_right_link"]
for side, suffix in (("left", "L"), ("right", "R")):
    links = "".join(f"/arm_link{i}_{suffix}" for i in range(1, 8))
    BODIES.append(f"{TURRET}/lift_{side}_link/base_link_{suffix}{links}"
                  f"/wrist_link1_{suffix}/palm_link_{suffix}")
MODE = globals().get("CONTACT_MODE", "A")
FIELDS = ["sim_elapsed_s", "dt_s", "base_x_m", "base_y_m", "base_z_m",
          "roll_deg", "pitch_deg", "front_yaw_deg", "base_speed_xy_m_s",
          "head_forward_mm", "head_left_mm", "head_height_mm",
          "left_lift_height_mm", "right_lift_height_mm", "tilt_500mm_forward_mm",
          "tilt_500mm_left_mm", "tilt_1500mm_forward_mm", "tilt_1500mm_left_mm"]
for side in ("left", "right"):
    FIELDS.extend([f"{side}_palm_body_forward_mm", f"{side}_palm_body_left_mm",
                   f"{side}_palm_body_up_mm", f"{side}_palm_world_z_mm"])


def measure(poses):
    # Physics tensors use xyzw. Logical front is the chassis local -X.
    base, head, left, right = poses[:4]
    x, y, z, qx, qy, qz, qw = base
    yaw = math.atan2(-2*(qw*qz+qx*qy), -(1-2*(qy*qy+qz*qz)))
    pitch = math.asin(max(-1., min(1., 2*(qx*qz-qw*qy))))
    roll = math.atan2(-2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
    dx, dy = head[0]-x, head[1]-y
    front = 1000*(dx*math.cos(yaw)+dy*math.sin(yaw))
    lateral = 1000*(-dx*math.sin(yaw)+dy*math.cos(yaw))
    # Virtual vertical rod rigidly attached to the chassis, yaw removed.
    a, b = math.sin(pitch)*math.cos(roll), -math.sin(roll)
    palms = []
    for palm in poses[4:]:
        # Transform world displacement through inverse yaw, pitch and roll.
        dx, dy, dz = (palm[i]-base[i] for i in range(3))
        u = dx*math.cos(yaw) + dy*math.sin(yaw)
        v = -dx*math.sin(yaw) + dy*math.cos(yaw)
        w = u*math.sin(pitch) + dz*math.cos(pitch)
        palms.extend([1000*(u*math.cos(pitch)-dz*math.sin(pitch)),
                      1000*(v*math.cos(roll)+w*math.sin(roll)),
                      1000*(-v*math.sin(roll)+w*math.cos(roll)), 1000*palm[2]])
    return [math.degrees(t) for t in (roll, pitch, yaw)] + [
        front, lateral, 1000*(head[2]-z), 1000*(left[2]-z), 1000*(right[2]-z),
        500*a, 500*b, 1500*a, 1500*b, *palms]


def vector(values):
    if hasattr(values, "detach"):
        values = values.detach().cpu().numpy()
    elif hasattr(values, "numpy"):
        values = values.numpy()
    return list(map(float, values[0]))


class Recorder:
    def __init__(self, stage, folder, mode):
        self.stage = stage
        self.folder = folder
        self.mode = mode
        self.views = None
        self.file = None
        self.steps = 0
        self.elapsed = 0.
        self.ready = False
        self.failed = False
        self.physics = omni.physx.get_physx_interface().subscribe_physics_on_step_events(
            self.on_step, False, 10)
        stream = omni.timeline.get_timeline_interface().get_timeline_event_stream()
        self.events = stream.create_subscription_to_pop(self.timeline_event)

    def finish(self):
        if self.file:
            self.file.close()
            print(f"[TILT] Saved {self.steps} rows: {self.file.name}")
        self.file = self.views = None
        self.steps = 0
        self.elapsed = 0.
        self.ready = False

    def close(self):
        self.physics = self.events = None
        self.finish()

    def timeline_event(self, event):
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            self.finish()
            self.failed = False

    def on_step(self, dt):
        if self.failed or dt <= 0:
            return
        try:
            if self.views is None:
                if omni.usd.get_context().get_stage() != self.stage:
                    raise RuntimeError("Stage changed. Run the recorder again on the new stage.")
                sim = SimulationManager.get_physics_simulation_view()
                if sim is None:
                    return
                self.views = [sim.create_rigid_body_view(path) for path in BODIES]
                if any(v.count != 1 for v in self.views):
                    raise RuntimeError("Cannot resolve one body per sensor. Check BODIES paths.")
                name = datetime.now().strftime(f"tilt_{self.mode}_%Y%m%d_%H%M%S_%f.csv")
                self.file = (self.folder/name).open("x", newline="", encoding="utf-8")
                self.writer = csv.writer(self.file)
                self.writer.writerow(FIELDS)
                print(f"[TILT] Recording {self.file.name}, dt={dt:.6f} s")
            poses = [vector(view.get_transforms()) for view in self.views]
            velocity = vector(self.views[0].get_velocities())
            if not all(math.isfinite(v) for row in poses+[velocity] for v in row):
                raise ValueError("Non-finite physics sample")
            self.elapsed += dt
            angles = measure(poses)
            speed = math.hypot(*velocity[:2])
            self.writer.writerow([self.elapsed, dt, *poses[0][:3], *angles[:3], speed, *angles[3:]])
            self.steps += 1
            if self.steps % 90 == 0:
                self.file.flush()
            if self.elapsed >= 2 and not self.ready:
                self.ready = True
                print("[TILT] Two sim seconds logged. Check the vehicle has settled before moving.")
        except Exception as exc:
            self.failed = True
            self.finish()
            print(f"[TILT] Recording halted: {exc}")


def main():
    stage = omni.usd.get_context().get_stage()
    if not stage or not stage.GetPrimAtPath("/World/WardTireTest"):
        raise RuntimeError("Open the Ward_A_Contact_1210 scene first.")
    if not omni.timeline.get_timeline_interface().is_stopped() or MODE not in ("A", "Rigid"):
        raise RuntimeError("Press timeline Stop. CONTACT_MODE must be A or Rigid.")
    wheels = [p for p in stage.Traverse() if p.GetName() == "wheel_contact_collider"
              and str(p.GetPath()).startswith(CHASSIS+"/")]
    if len(wheels) != 6:
        raise RuntimeError("Expected six wheel colliders.")
    folder = Path(stage.GetRootLayer().realPath).parent/"tilt_logs"
    folder.mkdir(exist_ok=True)
    previous = getattr(builtins, "_ward_tilt_monitor", None)
    if previous:
        previous.close()
    session = stage.GetSessionLayer()
    layers = session.subLayerPaths
    if previous and previous.layer.identifier in layers:
        layers.remove(previous.layer.identifier)
    layer = Sdf.Layer.CreateAnonymous("ward_tilt_test.usda")
    layers.insert(0, layer.identifier)
    try:
        with Usd.EditContext(stage, layer):
            scene = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/PhysicsScene"))
            scene.CreateTimeStepsPerSecondAttr().Set(180)
            if scene.GetTimeStepsPerSecondAttr().Get() != 180:
                raise RuntimeError("A stronger layer overrides the 180 Hz setting.")
            for p in wheels:
                caster = "caster" in str(p.GetPath())
                mat_path = "/World/WardTireTest/" + ("Caster_A" if caster else "Drive_A")
                if MODE == "Rigid":
                    mat_path = CHASSIS + "/PhysicsMaterials/" + ("CasterWheel" if caster else "Wheel")
                bind = UsdShade.MaterialBindingAPI(p)
                mat = UsdShade.Material.Get(stage, mat_path)
                if not mat or not bind.Bind(mat, materialPurpose="physics"):
                    raise RuntimeError("Cannot bind " + mat_path)
                actual = bind.ComputeBoundMaterial("physics")[0]
                if actual.GetPath() != mat.GetPath():
                    raise RuntimeError("Binding overridden at " + str(p.GetPath()))
                api = PhysxSchema.PhysxMaterialAPI(actual.GetPrim())
                k = api.GetCompliantContactStiffnessAttr().Get() if api else 0
                c = api.GetCompliantContactDampingAttr().Get() if api else 0
                if MODE == "A" and (not k or not c or api.GetCompliantContactAccelerationSpringAttr().Get()):
                    raise RuntimeError("Check PhysxMaterialAPI on " + mat_path)
                if MODE == "Rigid" and k:
                    raise RuntimeError("Original wheel material is compliant.")
                print(f"[TILT] {p.GetParent().GetName()} k={k} c={c}")
        recorder = Recorder(stage, folder, MODE)
        recorder.layer = layer
        builtins._ward_tilt_monitor = recorder
    except Exception:
        layers.remove(layer.identifier)
        raise
    print(f"[TILT] {MODE} | 180 Hz | 6 wheels verified. Press Play.")


if __name__ == "__main__":
    main()
