"""Compare committed research artifacts with the PR base, independent of checkout filters."""
import json
import os
import subprocess


def git(*args):
    return subprocess.check_output(["git", *args])


base = os.environ["BASE"]
changed = set(git("diff", "--no-renames", "--name-only", "-z", base, "HEAD").decode().split("\0"))

# Add new evidence separately. Existing snapshots and versioned releases stay intact.
protected = {
    "docs/source_manifest.json", "docs/supplement_manifest.json",
    "docs/ward-v7/RELEASE_ASSETS.json",
}
frozen = git("ls-tree", "-r", "-z", "--name-only", base, "--",
             "archive", "evidence", "assets", "navigation/v66", "navigation/t35/v66_24")
protected.update(frozen.decode().split("\0")[:-1])
# The imported snapshots also include audit utilities and reports outside those trees.
for manifest in ("docs/source_manifest.json", "docs/supplement_manifest.json"):
    entries = json.loads(git("show", f"{base}:{manifest}"))
    protected.update(entry["path"] for entry in entries)
if changed & protected:
    raise SystemExit(f"Preserve the released files. Use a new version: {sorted(changed & protected)}")
print(f"Checked {len(protected)} baseline paths")
