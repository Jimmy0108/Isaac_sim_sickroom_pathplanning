"""Check session coverage, planned settings and result provenance without Isaac Sim."""
import csv
import hashlib
import itertools
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def verify(version, controllers, directions):
    folder = ROOT / version
    count = 9 * controllers * len(directions)
    plan = rows(folder / "src" / f"PLAN_{count}.csv")
    results = rows(folder / "results/index.csv")
    contacts = rows(folder / "results/contact_index.csv")
    expected = set(itertools.product(directions, range(controllers), range(3), (0, 5, 10)))
    if not len(plan) == len(results) == len(contacts) == count:
        raise ValueError(f"{version}: missing records")
    # Session indexes are ordered by folder name. Only the contact index stores job IDs.
    jobs = {r["run"]: int(r["job"]) for r in contacts if r["status"] == "COMPLETE"}
    if set(jobs.values()) != set(range(1, count + 1)):
        raise ValueError(f"{version}: missing or duplicated job ID")
    for r in results:
        i = jobs[r["group"] + "/" + r["run"]]
        p = plan[i - 1]
        key = (r.get("direction", "FWD"), int(r["controller"][1:]), int(r["pose"][1]), int(float(r["L_kg"])))
        expected.remove(key)
        if (r["status"] != "COMPLETE" or float(r["R_kg"]) != key[-1]
                or float(r["L_kg"]) != key[-1] or float(r["speed"]) != 0.9
                or int(p.get("job", p.get("次序"))) != i
                or p.get("direction", "FWD") != key[0]
                or p.get("controller", p.get("控制器")) != r["controller"]
                or p.get("pose", p.get("姿勢"))[:2] != r["pose"][:2]
                or float(p.get("left_kg", p.get("左手kg"))) != key[-1]
                or float(p.get("right_kg", p.get("右手kg"))) != key[-1]):
            raise ValueError(f"{version}: plan and session differ on row {i}")
    if expected or {r["run"] for r in contacts} != {r["group"] + "/" + r["run"] for r in results}:
        raise ValueError(f"{version}: contact index mismatch")
    print(version, count, "complete trials, recorded Hz:", sorted({r["actual_Hz"] for r in results}))


if __name__ == "__main__":
    verify("v6", 3, ["FWD"])
    verify("v71", 4, ["FWD", "REV"])
    if "--full" in sys.argv:
        for line in (ROOT / "SHA256SUMS.txt").read_text().splitlines():
            digest, name = line.split("  ", 1)
            with (ROOT / name).open("rb") as f:
                if hashlib.file_digest(f, "sha256").hexdigest() != digest:
                    raise ValueError(f"Check Git LFS and file contents: {name}")
        for archive in ROOT.glob("*/raw/*.zip"):
            with zipfile.ZipFile(archive) as z:
                for name in ("index.csv", "contact_index.csv"):
                    member = next(n for n in z.namelist() if n.endswith("/" + name))
                    if z.read(member) != (archive.parents[1] / "results" / name).read_bytes():
                        raise ValueError(f"Index mismatch in {archive.name}")
        print("PASS checksums and original indexes")
