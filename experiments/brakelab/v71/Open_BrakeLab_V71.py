"""Run in Isaac Sim Script Editor. Opens the verified V71 panel only."""
import asyncio
import builtins
import hashlib
import os
from pathlib import Path
import runpy
import tempfile
import zipfile

ROOT = Path("/workspace")
SHA = "92853a6b627b2c28986663ed5fb4da8a940482a2d3200d2bc418d30240c3c317"

def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()

def prepare(root):
    if not root.is_dir():
        raise FileNotFoundError(f"Check ROOT in the script: {root}")
    found = []
    for base, dirs, files in os.walk(root):
        if len(Path(base).relative_to(root).parts) >= 4:
            dirs.clear()
        dirs[:] = [d for d in dirs if not d.startswith((".", "brake_data", "Kit"))]
        for name in files:
            if name.lower().startswith("brakelab_v71_full") and name.lower().endswith(".zip"):
                found.append(Path(base)/name)
    if not found:
        raise FileNotFoundError(f"Upload BrakeLab_V71_Full.zip under {root}, then retry")
    archive = next((p for p in sorted(found,key=lambda p:p.stat().st_mtime,reverse=True)
                    if digest(p)==SHA), None)
    if archive is None:
        raise ValueError(f"V71 ZIP checksum mismatch. Wait for upload or use the original ZIP: {found}")
    print("[V71] Verified", archive)
    dest = root/"BrakeLab_V71_Ready"
    with zipfile.ZipFile(archive) as z:
        if dest.is_dir() and not dest.is_symlink():
            # Preserve existing logs and user motor settings when reopening.
            if all(not (dest/n).is_symlink() and (dest/n).is_file()
                   and (dest/n).resolve().is_relative_to(dest.resolve())
                   and (n=="motor6.json" or digest(dest/n)==hashlib.sha256(z.read(n)).hexdigest())
                   for n in z.namelist()):
                return dest/"Brake30.usda"
            print("[V71] Existing folder differs. Keeping it intact.")
        if dest.exists() or dest.is_symlink():
            dest=Path(tempfile.mkdtemp(prefix="BrakeLab_V71_Ready_",dir=root))
        else:
            dest.mkdir()
        z.extractall(dest)
    return dest/"Brake30.usda"

async def open_panel():
    import omni.usd
    import omni.timeline
    import omni.kit.app
    ctx=omni.usd.get_context()
    tick=omni.kit.app.get_app().next_update_async
    def check():
        if not omni.timeline.get_timeline_interface().is_stopped() or getattr(getattr(builtins,"_ward_brake_panel",None),"busy",False):
            raise RuntimeError("Stop the simulation and finish the current batch before opening V71.")
    check()
    print("[V71] Checking ZIP and preparing scene...")
    scene=await asyncio.get_running_loop().run_in_executor(None,prepare,ROOT)
    check()
    current=ctx.get_stage()
    if current is None or Path(current.GetRootLayer().realPath).resolve()!=scene.resolve():
        if current and any(layer.dirty and not layer.anonymous for layer in current.GetUsedLayers()):
            raise RuntimeError("Save modified USD layers or open a new blank stage first, then retry.")
        print("[V71] Opening",scene)
        ok,error=await ctx.open_stage_async(str(scene))
        if not ok:
            raise RuntimeError(str(error))
    for _ in range(3):
        await tick()
    deadline=asyncio.get_running_loop().time()+180
    while ctx.get_stage_loading_status()[2]>0:
        if asyncio.get_running_loop().time()>deadline:
            raise RuntimeError('Loading timed out. Check USD references and retry.')
        await tick()
    check()
    stage=ctx.get_stage()
    if not stage or Path(stage.GetRootLayer().realPath).resolve()!=scene.resolve():
        raise RuntimeError("Stage changed. Reopen V71.")
    runpy.run_path(str(scene.with_name("ward_brake_v71.py")),run_name="__main__")
    print("[V71] READY - simulation stopped. Review settings before clicking AUTO 72.")
    print("[V71] Results:",scene.parent/"brake_data_v71")

def report(task):
    if not task.cancelled() and task.exception():
        print("[V71] ERROR:",repr(task.exception()))

if __name__=="__main__":
    prior=getattr(builtins,"_brakelab_v71_open_task",None)
    if prior and not prior.done():
        print("[V71] Already loading.")
    else:
        builtins._brakelab_v71_open_task=asyncio.ensure_future(open_panel())
        builtins._brakelab_v71_open_task.add_done_callback(report)

