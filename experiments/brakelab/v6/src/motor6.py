"""Wheel-side DC equivalent model. Optional offline replay: python motor6.py SESSION_DIRECTORY"""
import csv, json, math, sys
from pathlib import Path

def model(path):
    cfg=json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not cfg["enabled"]: return None
    for k in ("ratio","Kt_Nm_A","R_ohm","V_bus","gear_eff","inverter_eff","regen_fraction"):
        x=cfg[k]
        if type(x) not in (float,int) or not math.isfinite(x) or (x<=0 and k!="regen_fraction"):
            raise ValueError("Missing/invalid motor parameter "+k)
    if not (0<cfg["gear_eff"]<=1 and 0<cfg["inverter_eff"]<=1 and 0<=cfg["regen_fraction"]<=1):
        raise ValueError("Invalid efficiencies")
    return cfg

def replay(folder,cfg):
    energy={s:[0.,0.,0.] for s in ("left","right")}
    with (folder/"drive.csv").open() as src,(folder/"motor_estimates.csv").open("w",newline="") as dst:
        w=csv.writer(dst)
        w.writerow("sim_s,usd_side,shaft_est_Nm,current_est_A,bus_est_A,bus_est_W,draw_J,returned_J,net_Wh".split(","))
        for r in csv.DictReader(src):
            s=r["usd_side"]
            tau,omega,dt=map(float,(r["axis_Nm"],r["rad_s"],r["dt_s"]))
            eff=cfg["gear_eff"]
            shaft=tau/cfg["ratio"]*(1/eff if tau*omega>=0 else eff)
            current=shaft/cfg["Kt_Nm_A"]
            p=shaft*omega*cfg["ratio"]+current**2*cfg["R_ohm"]
            bus=p/cfg["inverter_eff"] if p>=0 else p*cfg["inverter_eff"]*cfg["regen_fraction"]
            e=energy[s]
            e[0]+=max(bus,0)*dt
            e[1]+=max(-bus,0)*dt
            e[2]=(e[0]-e[1])/3600
            w.writerow([r["sim_s"],s,shaft,current,bus/cfg["V_bus"],bus,*e])
    (folder/"motor_estimates.json").write_text(json.dumps(dict(params=cfg,draw_return_J_net_Wh=energy),indent=2))

if __name__=="__main__":
    cfg=model(Path(__file__).with_name("motor6.json"))
    if not cfg: raise SystemExit("Enter motor parameters and set enabled to true in motor6.json")
    files=list(Path(sys.argv[1]).rglob("drive.csv"))
    if not files: raise SystemExit("No drive.csv")
    for f in files: replay(f.parent,cfg)
    print("Updated",len(files),"runs in extracted folder")
