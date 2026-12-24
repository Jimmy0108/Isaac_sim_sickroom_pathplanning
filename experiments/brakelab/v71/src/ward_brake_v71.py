"""Brake Lab v7.1. Run from Script Editor on stopped Brake30.usda. Uses adjacent ward_tilt_test.py."""
import asyncio, zipfile, time
import csv
import json
import math
from pathlib import Path
from datetime import datetime

import numpy as np


CONTROLLERS=("B0","B1","B2","B3")

def sign(cfg):
    return {"FWD":1,"REV":-1}[cfg["direction"]]

def brake_step(v,previous,cap,dt,cfg):
    # v and previous are the incoming command speed and last applied deceleration.
    # Discrete triangular release: reserve enough speed for d, d-Jdt, ... to zero.
    d=cap
    if cfg["controller"]=="B3" and v>0:
        step=cfg["jerk_limit"]*dt
        n=max(1,math.ceil((math.sqrt(1+8*v/(dt*step))-1)/2))
        terminal=(v/dt)/n+step*(n-1)/2
        d=min(cap,previous+step,terminal)
    return max(0.,v-d*dt) if v-d*dt>1e-12 else 0.

J_FIELDS="body_jerk_rms body_jerk_abs_p95 body_jerk_abs_peak cmd_jerk_rms cmd_jerk_abs_peak b3_override_steps b3_limit_m_s3".split()
def export_jerk(tr):
    if not tr.rows:return {}
    t=np.array([r["sim_elapsed_s"] for r in tr.rows])
    a=-np.array([r["decel_50ms_m_s2"] for r in tr.rows])
    body=np.full(len(t),np.nan)
    body[1:-1]=(a[2:]-a[:-2])/(t[2:]-t[:-2])
    braking=(t>=tr.brake["sim_elapsed_s"])&(t<=(tr.stop or tr.rows[-1])["sim_elapsed_s"]) if tr.brake else np.zeros(len(t),bool)
    with (tr.folder/"jerk.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("sim_s,direction,braking,body_jerk_m_s3,cmd_jerk_m_s3,cmd_accel_m_s2,cmd_next_m_s,dynamic_cap_m_s2,b3_override".split(","))
        for i,r in enumerate(tr.rows):
            w.writerow([t[i],tr.cfg["direction"],int(braking[i]),body[i] if np.isfinite(body[i]) else "",r["cmd_jerk"],r["cmd_accel"],r["next_speed"],r["dynamic_limit"],r["b3_override"]])
    if not tr.stop:return {}
    x=body[braking]
    y=np.array([r["cmd_jerk"] for r in tr.rows])[braking]
    return dict(zip(J_FIELDS,[float(np.sqrt(np.mean(x*x))),float(np.percentile(abs(x),95)),float(max(abs(x))),float(np.sqrt(np.mean(y*y))),float(max(abs(y))),sum(r["b3_override"] for r in tr.rows),tr.cfg["jerk_limit"] if tr.cfg["controller"]=="B3" else None]))


def matrix(q):
    q=q/np.linalg.norm(q,axis=1)[:,None]
    x,y,z,w=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                     2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                     2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],1).reshape(-1,3,3)

def bound(poly, intercept, slope, maximum, reserve):
    # Project requested braking onto the intersection of all inward half-spaces.
    lo,hi=0.,maximum
    for a,b in zip(poly,poly[1:]+poly[:1]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        norm=math.hypot(dx,dy)
        room=((intercept[1]-a[1])*dx-(intercept[0]-a[0])*dy)/norm-reserve
        gain=slope*dy/norm
        if gain < -1e-10: hi=min(hi,-room/gain)
        elif gain > 1e-10: lo=max(lo,-room/gain)
        elif room<0: return 0.,False
    return (hi,True) if hi>=lo else (0.,False)

class Feedback:
    def __init__(self,registry,inertia,dt):
        self.m=np.array([r[1] for r in registry],float)
        self.M=self.m.sum()
        self.c=np.array([r[2:] for r in registry],float)
        self.I=np.asarray(inertia,float).reshape(-1,3,3)
        self.w=[i for i,r in enumerate(registry) if r[0].endswith("wheel_link")]
        if len(self.w)!=6 or len(self.I)!=len(self.m) or not np.isfinite(self.I).all() or not np.isfinite(self.m).all() or np.any(self.m<=0):
            raise ValueError("Bad mass, inertia or wheel registry")
        from collections import deque
        self.hist=deque(maxlen=13)
        self.dt=dt
        self.times=deque(maxlen=13)

    def update(self,f,cfg,dt=None):
        if dt is not None: self.dt=float(dt)
        self.times.append((self.times[-1] if self.times else 0.)+self.dt)
        f=np.asarray(f,float)
        R=matrix(f[:,3:])
        p=f[:,:3]+(R@self.c[:,:,None])[:,:,0]
        G=self.m@p/self.M
        if not np.isfinite(G).all() or G[2]<=0: raise ValueError("Invalid CoM")
        H=np.zeros(3)
        if self.hist:
            g0,p0,R0,_,_=self.hist[-1]
            relative=R@R0.transpose(0,2,1)
            omega=(relative-relative.transpose(0,2,1))[:,[2,0,1],[1,2,0]]/(2*self.dt)
            spin=(R@self.I@R.transpose(0,2,1)@omega[:,:,None])[:,:,0].sum(0)
            H=self.m@np.cross((p+p0-G-g0)*.5,(p-p0)/self.dt)+spin
        poly=convex_hull(f[self.w,:2])
        if len(poly)<3: raise ValueError("Degenerate support polygon")
        self.hist.append((G,p,R,H,poly))
        keys="com_x com_y com_z vx vy vz ax ay az Hx Hy Hz Hdot_x Hdot_y Hdot_z Fx Fy Fz Mx My Mz zmp_x zmp_y margin_m".split()
        info=dict.fromkeys(keys,"")
        cap=cfg["decel"]
        reserve=cfg["reserve"]
        lip,ok1=bound(poly,G[:2],sign(cfg)*G[2]/9.81,cap,reserve)
        dyn,ok2=0.,False
        if len(self.hist)==13:
            gs=np.array([v[0] for v in self.hist])
            g=gs[6]
            u=np.array(self.times)-self.times[6]
            fit=np.linalg.pinv(np.vander(u,3))
            acc=2*fit[0]@gs
            vel=fit[1]@gs
            hs=np.array([v[3] for v in self.hist])[1:]
            mid=(u[:-1]+u[1:])*.5
            v=mid-mid.mean()
            dH=(v/(v@v))@hs
            hc=hs.mean(0)-mid.mean()*dH
            force=self.M*(acc+[0,0,9.81])
            moment=dH+np.cross(g,force)
            if force[2]>0.1*self.M*9.81:
                zmp=np.array([-moment[1],moment[0]])/force[2]
                margin=edge_margin(zmp,self.hist[6][4])
                info.update(zip(keys,[*g,*vel,*acc,*hc,*dH,*force,*moment,*zmp,margin]))
                # Replace world ax with signed braking while retaining the world-frame intercept.
                slope=g[2]*self.M/force[2]
                dyn,ok2=bound(self.hist[6][4],zmp+[slope*acc[0],0],sign(cfg)*slope,cap,reserve)
        ctrl=cfg["controller"]
        allowed={"B0":cap,"B1":lip,"B2":dyn,"B3":dyn}[ctrl]
        info.update(lip_limit=lip,dynamic_limit=dyn,lip_feasible=int(ok1),dynamic_feasible=int(ok2),
                    allowed_decel=allowed)
        return info


def stable_rate(stats,dt,locked=None):
    # Keep warm-up callbacks out of the derivatives and contact trace.
    n=stats.get("startup_steps",0)+1
    stats["startup_steps"]=n
    hz=next((r for r in (180,60) if abs(dt*r-1)<.01),None)
    stats["streak"]=stats.get("streak",0)+1 if hz and stats.get("candidate")==hz else 1
    stats["candidate"]=hz
    if hz and stats["streak"]>=12 and (locked is None or hz==locked):
        return hz
    if n>=180:
        raise RuntimeError(f"No stable physics rate: required={locked or '180/60'} Hz, last dt={dt:.9f}s, observed={hz}.")
    return None

class BrakeTrial:
    def __init__(self, folder, config, backend, sensor):
        self.wall_start=time.monotonic()
        self.cfg = dict(config)
        self.prev_accel=0.
        self.cfg["jerk_limit"]=config["decel"]**2/config["speed"]
        self.sensor = sensor
        self.backend = backend
        for key, low, high in (("speed", .2, .9), ("decel", .3, 8.),
                               ("torque", 3., 40.), ("shoulder", 150., 250.)):
            if not low <= config[key] <= high:
                raise ValueError(f"{key} outside test range {low}..{high}")
        self.folder = Path(folder)/datetime.now().strftime("brake_%Y%m%d_%H%M%S_%f")
        self.folder.mkdir(parents=True)
        self.file = (self.folder/"samples.csv").open("x", newline="", encoding="utf-8")
        self.rows = []
        self.timing=dict(zero_callbacks=0,off_nominal=0,positive_steps=0,elapsed_s=0.,min_s=None,max_s=None)
        self.t = self.cmd = 0.
        self.brake = self.stop = self.quiet = self.at_speed = None
        self.phase = "settle"
        self.done = False
        self.write_summary("RUNNING")
        print("[BRAKE] Logs", self.folder)

    def write_summary(self, status, **values):
        data = dict(status=status, backend=self.backend, settings=self.cfg,
                    payload_total_kg=self.cfg["L"]+self.cfg["R"], ramp_up_m_s2=.2, wheel_radius_m=.08,
                    samples=len(self.rows), timing=self.timing, **values)
        temp = self.folder/"summary.tmp"
        temp.write_text(json.dumps(data, indent=2, allow_nan=False), encoding="utf-8")
        temp.replace(self.folder/"summary.json")

    def finish(self, status, **metrics):
        if not self.done:
            self.done = True
            self.cmd = 0.
            if len(self.rows)>getattr(self,"written",0):self.commit_row(self.rows[-1],self.rows[-1]["dt_s"])
            self.file.close()
            window=[r["margin_m"] for r in self.rows if r["estimate_sim_s"]!="" and self.brake and
                    self.brake["sim_elapsed_s"]<=r["estimate_sim_s"]<=(self.stop or self.rows[-1])["sim_elapsed_s"]]
            metrics.update(min_dynamic_margin_m=min(window,default=None),wall_s=time.monotonic()-self.wall_start)
            if status=="COMPLETE" and not window:
                status="NO_DYNAMIC_ESTIMATE"
            try:
                metrics.update(export_jerk(self))
            except Exception as err:
                status="ERROR"
                metrics["detail"]="Jerk export failed: "+str(err)
            self.write_summary(status, **metrics)
            export(self)
            print("[BRAKE]", status, metrics)
        return 0.

    def record(self, dt, poses, wheel_rad_s):
        if self.done:
            return 0.
        if not 0 < dt < .02 or not np.isfinite(poses).all() or not np.isfinite(wheel_rad_s).all():
            return self.finish("INVALID_SAMPLE")
        self.t += dt
        t = self.t
        q=sign(self.cfg)  # FWD along -X, REV along +X. Keep raw world coordinates.
        x, y, z = poses[0][:3]
        a = self.sensor.measure(poses)
        row = dict(zip(self.sensor.FIELDS, [t, dt, x, y, z, *a[:3], 0., *a[3:]]))
        if not hasattr(self,"feedback"):
            self.feedback=Feedback(self.registry,self.inertia,dt)
        row.update(self.feedback.update(self.frames[-1],self.cfg,dt))
        row["estimate_sim_s"]=self.rows[-6]["sim_elapsed_s"] if row["Fz"]!="" else ""
        row["phase"] = self.phase
        row["target_m_s"] = self.cmd
        row["left_rad_s"], row["right_rad_s"] = wheel_rad_s
        prev = self.rows[-1] if self.rows else row
        row["base_speed_xy_m_s"] = math.hypot(x-prev["base_x_m"], y-prev["base_y_m"])/dt
        row["forward_m_s"] = (prev["base_x_m"]-x)/dt
        # Use a 50 ms window in simulation time, including fractional boundary.
        cut=t-.05
        k=len(self.rows)-1
        while k>0 and self.rows[k]["sim_elapsed_s"]>cut:
            k-=1
        old=self.rows[k] if self.rows else row
        start=old["sim_elapsed_s"]
        ox,ov=old["base_x_m"],old["v_50ms_m_s"] if self.rows else 0.
        if start<cut and k+1<len(self.rows):
            nxt=self.rows[k+1]
            ratio=(cut-start)/(nxt["sim_elapsed_s"]-start)
            ox+=ratio*(nxt["base_x_m"]-ox)
            ov+=ratio*(nxt["v_50ms_m_s"]-ov)
            start=cut
        span=t-start
        v=q*(ox-x)/span if span else 0.
        row["v_50ms_m_s"]=v
        row["wheel_mean_m_s"] = -.08*sum(wheel_rad_s)/2
        row["direction"]=self.cfg["direction"]
        row["travel_m_s"]=q*row["forward_m_s"]
        row["body_signed_50ms_m_s"]=q*v
        row["speed_gap_m_s"] = q*(row["forward_m_s"] - row["wheel_mean_m_s"])
        row["decel_50ms_m_s2"] = (ov-v)/span if span else 0.
        row["distance_from_brake_m"] = q*(self.brake["base_x_m"]-x) if self.brake else 0.
        row.update(cmd_jerk=0.,cmd_accel=0.,next_speed=0.,b3_override=0,body_jerk_live="")
        if len(self.rows)>=2:
            older=self.rows[-2]
            row["body_jerk_live"]=(older["decel_50ms_m_s2"]-row["decel_50ms_m_s2"])/(t-older["sim_elapsed_s"])
        if not self.rows:
            self.writer = csv.DictWriter(self.file, fieldnames=list(row))
            self.writer.writeheader()
        self.rows.append(row)
        # Commit the row after the controller selects the next target.
        if len(self.rows)%90 == 0:
            self.file.flush()
        if max(abs(a[0]),abs(a[1]))>12 or abs(y+.55)>.14 or x < -2.85 or x > 2.5:
            return self.finish("OUTSIDE_TEST_ENVELOPE", time_s=t)
        if t > 2.5:
            for side in ("left","right"):
                key=side+"_palm_body_"
                err=math.dist([row[key+k+"_mm"] for k in ("forward","left","up")],self.cfg["expected"][side])
                if err>80:
                    return self.finish("ARM_NOT_HELD",side=side,error_mm=err,time_s=t,phase=self.phase)
        if self.phase == "settle":
            if t > 4. and abs(v)<.01 and max(map(abs, wheel_rad_s))<.2:
                self.phase = "accelerate"
            elif t > 8.:
                return self.finish("NOT_SETTLED")
        elif self.brake is None:
            self.cmd=min(self.cfg["speed"], self.cmd+.2*dt)
            if self.cmd==self.cfg["speed"] and abs(v-self.cmd)<.025:
                if self.at_speed is None:
                    self.at_speed = t
                self.phase = "cruise"
                if t-self.at_speed >= .4:
                    self.brake=row
                    self.phase="brake"
                    print(f"[BRAKE] Actual initial speed {v:.4f} m/s at {t:.3f} s")
            else:
                self.at_speed=None
            if self.brake is None and (t>15 or q*(self.rows[0]["base_x_m"]-x)>3.2):
                return self.finish("CRUISE_NOT_REACHED", speed_m_s=v)
        if self.brake is not None:
            self.cmd=brake_step(self.cmd,max(0.,-self.prev_accel),row["allowed_decel"],dt,self.cfg)
            if self.cmd==0 and abs(v)<.01 and row["base_speed_xy_m_s"]<.025 and max(map(abs,wheel_rad_s))<.2:
                if self.quiet is None:
                    self.quiet = row
                if self.stop is None and t-self.quiet["sim_elapsed_s"]>=.35:
                    self.stop=self.quiet
                    self.phase="observe"
            else:
                self.quiet=self.stop=None
                self.phase="brake"
            if self.stop and t-self.stop["sim_elapsed_s"]>=3.:
                return self.summarize()
            if t-self.brake["sim_elapsed_s"]>9.:
                return self.finish("STOP_NOT_CONFIRMED")
        self.commit_row(row,dt)
        return self.cmd

    def commit_row(self,row,dt):
        acc=(self.cmd-row["target_m_s"])/dt
        jerk=(acc-self.prev_accel)/dt
        row.update(cmd_accel=acc,cmd_jerk=jerk,next_speed=self.cmd,
                   b3_override=int(self.cfg["controller"]=="B3" and self.brake is not None and abs(jerk)>self.cfg["jerk_limit"]+1e-6))
        self.prev_accel=acc
        self.writer.writerow(row)
        self.written=len(self.rows)

    def summarize(self):
        start=self.brake["sim_elapsed_s"]
        stop=self.stop["sim_elapsed_s"]
        duration=stop-start
        times=np.array([r["sim_elapsed_s"] for r in self.rows])
        v0=self.brake["v_50ms_m_s"]
        # First downward threshold crossings with linear interpolation on filtered velocity.
        def crossing(fraction):
            threshold=v0*fraction
            prev=self.brake
            for row in self.rows:
                if row["sim_elapsed_s"]<=start:
                    continue
                if row["v_50ms_m_s"]<=threshold:
                    ratio=(prev["v_50ms_m_s"]-threshold)/(prev["v_50ms_m_s"]-row["v_50ms_m_s"])
                    return prev["sim_elapsed_s"]+ratio*row["dt_s"]
                prev=row
            raise ValueError("Missing speed crossing")
        metrics = dict(brake_time_s=start, stop_time_s=stop, duration_s=duration,
                       decel_90_to_10_m_s2=.8*v0/(crossing(.1)-crossing(.9)),
                       max_travel_excursion_m=max(r["distance_from_brake_m"] for r in self.rows),
                       initial_speed_m_s=self.brake["v_50ms_m_s"],
                       stopping_distance_m=self.stop["distance_from_brake_m"],
                       mean_decel_m_s2=(self.brake["v_50ms_m_s"]-self.stop["v_50ms_m_s"])/duration,
                       peak_decel_50ms_m_s2=max(r["decel_50ms_m_s2"] for r in self.rows
                                               if start<=r["sim_elapsed_s"]<=stop+.05))
        for field in ("pitch_deg","roll_deg","head_forward_mm","left_palm_world_z_mm",
                      "right_palm_world_z_mm","left_palm_body_up_mm","right_palm_body_up_mm"):
            values=np.array([r[field] for r in self.rows])
            baseline=values[(times>=start-.25)&(times<start)]
            tail=values[times>=stop]
            metrics[field]=dict(pre_brake_mean=float(np.mean(baseline)),
                                pre_brake_pp=float(np.ptp(baseline)),
                                braking_pp=float(np.ptp(values[(times>=start)&(times<=stop)])),
                                peak_change=float(np.max(np.abs(values[times>=start]-np.mean(baseline)))),
                                post_stop_pp=float(np.ptp(tail)),
                                post_stop_rms=float(np.mean((tail-np.mean(tail))**2)**.5))
        return self.finish("COMPLETE",**metrics)

# Adapted from arm_load.py
LIFT = 0.40                                   # m, both lifts, as stowed
STOW = {"arm_joint1": -90.0, "arm_joint2": -90.0, "arm_joint3": 60.0, "arm_joint4": -45.0}
STRAIGHT = {"arm_joint3": 0.0, "arm_joint4": 0.0, "arm_joint5": 0.0, "arm_joint6": 0.0,
            "arm_joint7": 0.0}
FORWARD = {"arm_joint1": 0.0, "arm_joint2": 90.0, **STRAIGHT}
SIDE = {"arm_joint1": 0.0, "arm_joint2": 0.0, **STRAIGHT}

def edge_margin(point, polygon) -> float:
    """Signed distance from `point` (x, y) to the boundary of the convex `polygon` (counter-
    clockwise (x, y) list): positive inside, negative outside. Sugano et al.'s d(zmp)."""
    best = float("inf")
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        length = (ex * ex + ey * ey) ** 0.5
        # Inward normal of a counter-clockwise edge is (-ey, ex).
        best = min(best, ((point[0] - ax) * -ey + (point[1] - ay) * ex) / length)
    return best


def convex_hull(points):
    """Counter-clockwise convex hull of (x, y) points (monotone chain)."""
    pts = sorted(set((round(x, 6), round(y, 6)) for x, y in points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]

from pxr import UsdGeom as G, UsdPhysics as P, Gf
ROOT="/World/AGV_configured_v66/CustomRobot_v3/Physics/"
POSE={"P0_tucked":(STOW,STOW),"P1_forward":(FORWARD,FORWARD),"P2_side":(SIDE,SIDE),
      "P3_side_L":(SIDE,STOW),"P4_side_R":(STOW,SIDE)}
def configure(st, sensor, cfg, original):
    # Isolate the original floor in the temporary test layer only.
    cfg["lane"]="ward_floor_only"
    if sign(cfg)<0:
        attr=st.GetPrimAtPath("/World/AGV_configured_v66").GetAttribute("xformOp:translate")
        origin=attr.Get()
        attr.Set(Gf.Vec3d(-2.0,origin[1],origin[2]))
    for name in ("sickroom_01","Box_01","Coca_Cola_Can_01","Cube"):
        prim=st.GetPrimAtPath("/World/"+name)
        if prim:
            prim.SetActive(False)
    coll=st.GetPrimAtPath("/World/Colider_01")
    if not coll.GetChild("floor"):
        raise RuntimeError("Missing original floor")
    for prim in list(coll.GetChildren()):
        if prim.GetName()!="floor":
            prim.SetActive(False)
    joints=ROOT
    def set_joint(name, q):
        joint=st.GetPrimAtPath(joints+name)
        b=st.GetPrimAtPath(joint.GetRelationship("physics:body1").GetTargets()[0])
        axis=Gf.Vec3d.Axis("XYZ".index(joint.GetAttribute("physics:axis").Get()))
        linear=joint.IsA(P.PrismaticJoint)
        kind="linear" if linear else "angular"
        rot0=Gf.Quatd(joint.GetAttribute("physics:localRot0").Get())
        rot1=Gf.Quatd(joint.GetAttribute("physics:localRot1").Get())
        pos=Gf.Vec3d(joint.GetAttribute('physics:localPos0').Get())
        assert joint.GetAttribute('physics:localPos1').Get().GetLength()<1e-6
        if linear:
            pos+=rot0.Transform(axis*q)
        else:
            rot=rot0*Gf.Rotation(axis,q).GetQuat()*rot1.GetInverse()
            b.GetAttribute("xformOp:orient").Set(Gf.Quatf(rot))
        b.GetAttribute("xformOp:translate").Set(pos)
        joint.GetAttribute("drive:"+kind+":physics:targetPosition").Set(q)
        joint.GetAttribute("state:"+kind+":physics:position").Set(q)

    cfg["targets"]={}
    for side,targets in zip("LR",POSE[cfg["pose"]]):
        for k,q in {**STRAIGHT,**targets}.items():
            name=k+"_"+side
            set_joint(name,q)
            cfg["targets"][name]=q
    for side,palm in zip("LR",sensor.BODIES[4:]):
        kg=cfg[side]
        p=st.GetPrimAtPath(palm)
        cube=G.Imageable(p.GetChild("Payload15"))
        cube.GetVisibilityAttr().Set("inherited" if kg else "invisible")
        mass=P.MassAPI(original.GetPrimAtPath(palm))
        m=mass.GetMassAttr().Get()
        c=np.array(mass.GetCenterOfMassAttr().Get())
        R=np.array(Gf.Matrix3d(Gf.Quatd(mass.GetPrincipalAxesAttr().Get())))
        I=R.T@np.diag(mass.GetDiagonalInertiaAttr().Get())@R
        I+=np.eye(3)*kg*.13**2/6 + m*kg/(m+kg)*(c@c*np.eye(3)-np.outer(c,c))
        vals,U=np.linalg.eigh(I)
        if np.linalg.det(U)<0: U[:,2]*=-1
        mass=P.MassAPI(p)
        mass.GetMassAttr().Set(m+kg)
        mass.GetCenterOfMassAttr().Set(Gf.Vec3f(*(c*m/(m+kg)).tolist()))
        mass.GetDiagonalInertiaAttr().Set(Gf.Vec3f(*vals.tolist()))
        mass.GetPrincipalAxesAttr().Set(Gf.Quatf(Gf.Matrix3d(*U.T.ravel().tolist()).ExtractRotation().GetQuat()))

    cache=G.XformCache()
    base=cache.GetLocalToWorldTransform(st.GetPrimAtPath(sensor.BODIES[0])).GetInverse()
    cfg["expected"]={}
    for side,path in zip(("left","right"),sensor.BODIES[4:]):
        x,y,z=(cache.GetLocalToWorldTransform(st.GetPrimAtPath(path))*base).ExtractTranslation()
        cfg["expected"][side]=[-1000*x,-1000*y,1000*z]

def dynamics(frames,reg,dt):
    # World xyz in metres, quaternion xyzw. Sugano 1993 p.833 equations 4-5.
    m=np.array([r[1] for r in reg])
    c=np.array([r[2:] for r in reg])
    xyz,q=frames[:,:,:3],frames[:,:,3:]
    u=2*np.cross(q[:,:,:3],c)
    p=xyz+c+q[:,:,3:]*u+np.cross(q[:,:,:3],u)
    if not np.isfinite(p).all() or np.any(m<=0):
        raise ValueError("Invalid mass or pose")
    com=(p*m[None,:,None]).sum(1)/m.sum()
    # Centred local quadratic fit over 11 physics steps.
    h=5
    times=np.cumsum(np.broadcast_to(dt,(len(p),)))
    win=np.lib.stride_tricks.sliding_window_view(times,2*h+1)
    u=win-win[:,h:h+1]
    weights=2*np.linalg.pinv(np.stack([u*u,u,np.ones_like(u)],axis=-1))[:,0,:]
    a=sum(weights[:,i,None,None]*p[i:i+len(p)-2*h] for i in range(2*h+1))
    pc=p[h:-h]
    normal=m*(9.81+a[:,:,2])
    den=normal.sum(1)
    valid=den>1e-6
    zmp=((normal[:,:,None]*pc[:,:,:2]-m[None,:,None]*pc[:,:,2:]*a[:,:,:2]).sum(1)
         /np.where(valid,den,np.nan)[:,None])
    return com,zmp,den,h

def export(tr):
    try:
        if hasattr(tr,"meter"):
            tr.meter.close()
        if tr.rows and getattr(tr,"registry_ready",False) and len(tr.frames)==len(tr.rows):
            if hasattr(tr,"joints"):
                with (tr.folder/"joints_SI.csv").open("w",newline="") as fd:
                    out=csv.writer(fd)
                    out.writerow(["sim_s",*tr.joint_names])
                    for row,angles in zip(tr.rows,tr.joints):
                        out.writerow([row["sim_elapsed_s"],*angles])
            np.save(tr.folder/"inertia_local.npy",tr.inertia)
            reg=tr.registry
            f=np.asarray(tr.frames,dtype=float)
            with (tr.folder/"RIGID_BODY_REGISTRY.csv").open("w",newline="") as file:
                csv.writer(file).writerows([["link","kg","cx","cy","cz"],*reg])
            np.savez_compressed(tr.folder/"links.npz",world_xyz_xyzw=f.astype('f'))
            if len(f)>10:
                com,zmp,den,h=dynamics(f,reg,[r["dt_s"] for r in tr.rows])
                wheels=[i for i,r in enumerate(reg) if r[0].endswith("wheel_link")]
                if len(wheels)!=6:
                    raise ValueError("Expected six wheel centres: "+str(wheels))
                with (tr.folder/"stability.csv").open("w",newline="") as file:
                    writer=csv.writer(file)
                    writer.writerow("sim_s,com_world_x,com_world_y,com_world_z,zmp_world_x,zmp_world_y,normal_est_N,nominal_margin_m".split(","))
                    for j,pt in enumerate(zmp):
                        i=j+h
                        hull=convex_hull(f[i,wheels,:2])
                        margin=edge_margin(pt,hull) if len(hull)>=3 and np.isfinite(pt).all() else float("nan")
                        writer.writerow([tr.rows[i]["sim_elapsed_s"],*com[i],*pt,den[j],margin])
        if "job" not in tr.cfg: report(tr.folder.parent.parent)
    except Exception as exc:
        import traceback
        (tr.folder/"export_error.txt").write_text(traceback.format_exc())
        print("[BRAKE] Export error",exc)
        if "job" not in tr.cfg: report(tr.folder.parent.parent)

def report(batch):
    import html
    groups={}
    with (batch/"contact_index.csv").open("w",newline="",encoding="utf-8-sig") as cf:
        cw=csv.writer(cf)
        fields=["static_weight_ratio","friction_patches","braking_pairs","brake_rmse_mm","brake_peak_mm","warnings"]
        cw.writerow(["run","job","status","electrical_estimates",*fields])
        for file in sorted(batch.glob("*/*/summary.json")):
            record=json.loads(file.read_text())
            q=file.parent/"contact_summary.json"
            o=json.loads(q.read_text()) if q.exists() else dict(warnings=["missing contact summary"])
            cw.writerow([file.parent.relative_to(batch).as_posix(),record["settings"].get("job"),record["status"],(file.parent/"motor_estimates.csv").exists(),*[o.get(k) for k in fields]])
    with (batch/"index.csv").open("w",newline="",encoding="utf-8-sig") as file:
        writer=csv.writer(file)
        writer.writerow("group,run,status,direction,pose,L_kg,R_kg,speed,decel,torque,shoulder,distance_m,mean_decel,pitch_pp,roll_pp,min_nominal_margin_m,controller,min_dynamic_margin_m,wall_s,actual_Hz,feedback_delay_ms".split(",")+J_FIELDS)
        for path in sorted(batch.glob("*/*/summary.json")):
            d=json.loads(path.read_text())
            c=d["settings"]
            stability=path.parent/"stability.csv"
            margin=""
            if stability.exists():
                with stability.open() as sf:
                    vals=[float(r["nominal_margin_m"]) for r in csv.DictReader(sf) if d.get("brake_time_s",0)<=float(r["sim_s"])<=d.get("stop_time_s",1e9)]
                    margin=min(filter(math.isfinite,vals),default="")
            writer.writerow([path.parents[1].name,path.parent.name,d["status"],c["direction"],*[c[k] for k in ("pose","L","R","speed","decel","torque","shoulder")],d.get("stopping_distance_m",""),d.get("mean_decel_m_s2",""),*[d.get(k,{}).get("braking_pp","") for k in ("pitch_deg","roll_deg")],margin,c["controller"],d.get("min_dynamic_margin_m"),d.get("wall_s"),c.get("actual_Hz"),c.get("feedback_delay_ms"),*[d.get(k) for k in J_FIELDS]])
            if d["status"]=="COMPLETE":
                key=(c["direction"]+" "+c["controller"],)+tuple(c[k] for k in ("L","R","speed","decel","torque","shoulder"))
                groups.setdefault(key,[]).append((path,c["pose"],d))
    with (batch/"velocity.html").open("w",encoding="utf8") as page:
        print('<meta charset="utf-8"><style>body{font:16px sans-serif;margin:4%}svg{max-width:1000px;width:100%}</style><h1>Brake Lab | measured speed vs simulation time</h1>',file=page)
        for key,runs in groups.items():
            print("<h3>%s | L/R %g/%g kg | %g m/s | %g m/s² | wheel %g Nm | shoulder %g Nm</h3>"%key,file=page)
            xmax=math.ceil(max(d["stop_time_s"] for _,_,d in runs)+3.1)
            print('<svg viewBox="0 0 960 340">',file=page)
            for i in range(11):
                y=280-25*i
                print(f'<path stroke="#ccc" d="M50 {y}H940"/><text x="8" y="{y}">{i/10}</text>',file=page)
            for i in range(0,xmax+1,2):
                print(f'<text x="{50+880*i/xmax}" y="311">{i}s</text>',file=page)
            for path,pose,d in runs:
                col=["#167773","#c44727","#245eb1","#8633aa","#836218"][list(POSE).index(pose)]
                with (path.parent/"samples.csv").open() as sf:
                    pts=" ".join("%.2f,%.2f"%(50+880*float(r["sim_elapsed_s"])/xmax,280-250*float(r["v_50ms_m_s"])) for r in csv.DictReader(sf))
                print(f'<polyline stroke="{col}" fill="none" stroke-width="2" points="{pts}"><title>{pose} {path.parent.name}</title></polyline>',file=page)
            print('</svg><br>',file=page)
            for path,pose,d in runs:
                col=["#167773","#c44727","#245eb1","#8633aa","#836218"][list(POSE).index(pose)]
                print(f'<span style="color:{col}">{pose} ? {path.parent.name} ? {d["stopping_distance_m"]:.3f} m</span><br>',file=page)

"""Run from Isaac Sim Script Editor in Brake30.usda, with timeline stopped."""
import builtins
import math
import runpy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import omni.physx
import omni.timeline
import omni.usd
import omni.ui as ui
from pxr import Sdf, Usd, UsdPhysics


def live_values(tr):
    c=tr.cfg
    identity=f"{c['direction']} / {c['controller']}  /  {c['pose']}  /  L {c['L']:g} kg   R {c['R']:g} kg"
    if not tr.rows:
        return ["Waiting for physics...",identity]+["--"]*11
    r=tr.rows[-1]
    t=r["sim_elapsed_s"]
    speed=r["v_50ms_m_s"]
    phase=tr.phase.upper() if not tr.done else "LAST SAMPLE"
    brake=tr.brake
    stop=tr.stop
    bt=(stop or r)["sim_elapsed_s"]-brake["sim_elapsed_s"] if brake else 0.
    distance=(stop or r)["distance_from_brake_m"]
    vals=[
        f"{speed:+.3f} m/s    |    target {r['target_m_s']:.3f} m/s",
        identity,
        f"{phase}     {t:.2f} s sim     |     {tr.timing.get('mean_Hz',0):.1f} Hz",
        f"{r['decel_50ms_m_s2']:+.2f} m/s^2    |    limit {r['allowed_decel']:.2f}",
        f"{distance:.3f} m   /   {bt:.3f} s" if brake else "--",
        f"{r['pitch_deg']:+.3f} deg    /    {r['roll_deg']:+.3f} deg",
        "--","--","--","--","--","--"]
    if r["estimate_sim_s"]!="":
        vals[6]=f"{r['com_x']:.3f}   {r['com_y']:.3f}   {r['com_z']:.3f} m"
        vals[7]=f"{r['zmp_x']:.3f}   {r['zmp_y']:.3f} m    |    {1000*r['margin_m']:.1f} mm"
        # The online estimate refers to the sample six steps earlier.
        if len(tr.meter.data)>=7:
            stamp,_,x,y=tr.meter.data[-7]
            if x is not None and abs(stamp-r["estimate_sim_s"])<1e-5:
                vals[8]=f"{x:.3f}   {y:.3f} m    |    {1000*math.hypot(x-r['zmp_x'],y-r['zmp_y']):.1f} mm"
    for i,stem in enumerate(("front_{}_caster","{}_drive","rear_{}_caster")):
        pair=[]
        for side in ("left","right"):
            item=tr.live_loads.get(stem.format(side)+"_wheel_link")
            pair.append("--" if item is None or abs(item[0]-t)>1e-5 else
                        (f"{item[6]:.1f} N" if item[3] else "no contact report"))
        vals[9+i]="   /   ".join(pair)
    live=r["body_jerk_live"]
    body=f"{live:+.2f}" if live!="" else "--"
    vals.append(f"{body}   /   {r['cmd_jerk']:+.2f} m/s^3")
    if c["controller"]=="B3":vals[1]+=f"   J={c['jerk_limit']:.2f}"
    return vals


def monitor_wheels(tr):
    tr.live_loads={}
    original=tr.meter.wh
    loads=tr.live_loads
    def observe(row):
        result=original(row)
        loads[row[1]]=row
        return result
    tr.meter.wh=observe


class BrakePanel:
    def __init__(self, stage):
        self.busy=False
        self.stage = stage
        self.folder = Path(stage.GetRootLayer().realPath).parent
        self.sensor = SimpleNamespace(**runpy.run_path(str(self.folder/"ward_tilt_test.py")))
        self.instrument=runpy.run_path(str(self.folder/"measure6.py"))
        self.motor=runpy.run_path(str(self.folder/"motor6.py"))
        self.elec=self.motor["model"](self.folder/"motor6.json")
        self.Trial = BrakeTrial
        self.original = Usd.Stage.Open(str(self.folder/"Ward_CustomRobot_v3.usd"))
        self.new_session()
        self.session = stage.GetSessionLayer()
        self.layer = self.trial = self.sim = self.art = self.subscription = None
        self.timeline = omni.timeline.get_timeline_interface()
        self.events = self.timeline.get_timeline_event_stream().create_subscription_to_pop(self.event)
        self.window = ui.Window("Ward | Brake Lab v7.1", width=610, height=745)
        self.inputs = {}
        with self.window.frame:
            with ui.VStack(spacing=5):
                ui.Label("Single test controller | AUTO 72 uses all four | reserve = 50 mm")
                ui.Label("6 wheel contacts + joint wrenches | "+("Electrical estimates ON" if self.elec else "Mechanical energy only"))
                self.rate_label=ui.Label("Physics: request 180 Hz | stable 60 Hz fallback | batch rate locked")
                self.session_label=ui.Label(self.batch.name,height=21)
                self.readouts=[ui.Label("-- m/s",height=36,style={"font_size":23,"color":0xffa1efd0})]
                with ui.HStack(height=28,spacing=6):
                    ui.Button("Settings",clicked_fn=lambda:self.show_live(False))
                    ui.Button("Live data",clicked_fn=lambda:self.show_live(True))
                self.settings_box=ui.VStack(spacing=4,height=372)
                with self.settings_box:
                    ui.Label("B3: J = decel^2 / speed (4.44 m/s^3 at defaults); ZMP cap first",height=22)
                    self.direction=ui.ComboBox(0,"FWD  -X","REV  +X")
                    self.ctrl=ui.ComboBox(0,"B0 Fixed ramp","B1 CoM LIP-ZMP","B2 Dynamic ZMP","B3 Dynamic ZMP + Jerk")
                    with ui.HStack():
                        self.pose=ui.ComboBox(1,*POSE)
                        ui.Button("New session", clicked_fn=self.new_session)
                    for key, label, value in [
                        ("L", "USD L load [0-15 kg]", 0.),
                        ("R", "USD R load [0-15 kg]", 0.),
                        ("speed", "Initial speed [0.2 - 0.9 m/s]", .9),
                        ("decel", "Wheel target decel [0.3 - 8 m/s^2]", 2.),
                        ("torque", "Torque limit PER wheel [3 - 40 N m]", 5.),
                        ("shoulder", "Shoulder limit [150 stock - 250 N m]", 150.)]:
                        with ui.HStack():
                            ui.Label(label, width=315)
                            model = ui.FloatField().model
                            model.set_value(value)
                            self.inputs[key] = model
                self.live_box=ui.VStack(spacing=3,height=372,visible=False)
                with self.live_box:
                    for name in ("Active test","Phase / time","Decel (+ braking)","Brake distance / time",
                                 "Pitch / roll","CoM XYZ","ZMP XY / margin","CoP XY / ZMP error",
                                 "Front L / R","Drive L / R","Rear L / R","Jerk body / cmd"):
                        with ui.HStack(height=23):
                            ui.Label(name,width=178,style={"color":0xffd7c4ac})
                            self.readouts.append(ui.Label("--"))
                    ui.Label("USD wheel names | speed 50 ms | body jerk delayed 1 step",height=21)
                with ui.HStack():
                    ui.Button("RUN / Play", clicked_fn=self.start)
                    ui.Button("STOP / reset", clicked_fn=self.stop)
                ui.Label("AUTO FWD + REV | P0/P1/P2 x 0/5/10 kg per hand")
                with ui.HStack():
                    ui.Button("AUTO 72", clicked_fn=lambda:self.auto(1))
                    ui.Button("Resume", clicked_fn=lambda:self.auto(0))
                self.status = ui.Label("Ready. Simulation only. No T35 required.", word_wrap=True, height=55)

        self.live_task=asyncio.ensure_future(self.refresh_monitor())

    def show_live(self,enabled):
        self.settings_box.visible=not enabled
        self.live_box.visible=enabled

    def paint(self,values):
        for label,value in zip(self.readouts,values):
            if label.text!=value:
                label.text=value

    async def refresh_monitor(self):
        warned=False
        while True:
            await asyncio.sleep(.1)
            try:
                if self.trial is not None and self.window.visible:
                    self.paint(live_values(self.trial))
            except Exception as error:
                if not warned:
                    print("[DISPLAY ONLY]",repr(error))
                    warned=True

    def auto(self, repeats):
        if self.busy or not self.timeline.is_stopped():
            self.status.text="Stop the current run first."
            return
        root=self.folder/"brake_data_v71"
        if repeats:
            self.new_session()
            params={k:round(m.get_value_as_float(),5) for k,m in self.inputs.items() if k not in ("L","R")}
            self.batch.mkdir(parents=True)
            state=dict(params=params,total=72,results=[],finished=False,version="7.1",reserve=.05)
        else:
            for file in sorted(root.glob("session_*/batch.json"),reverse=True):
                state=json.loads(file.read_text())
                if not state["finished"] and state.get("version") =="7.1":
                    self.batch=file.parent
                    break
            else:
                self.status.text="No unfinished batch."
                return
        self.switch_live=True
        self.batch_state=state
        self.busy=True
        self.abort=False
        self.task=asyncio.ensure_future(self.sequence(state))

    async def sequence(self,state):
        import omni.kit.app
        import time
        root=self.batch
        tick=omni.kit.app.get_app().next_update_async
        started=time.monotonic()
        initial=len(state["results"])
        def save():
            temp=root/"batch.tmp"
            temp.write_text(json.dumps(state,indent=2))
            temp.replace(root/"batch.json")
        error=""
        try:
            save()
            while len(state["results"])<state["total"] and not self.abort:
                i=len(state["results"])
                pose=list(POSE)[i%3]
                kg=(0,5,10)[(i//3)%3]
                job=dict(state["params"],pose=pose,L=kg,R=kg,direction=("FWD","REV")[i//36],controller=CONTROLLERS[(i%36)//9],repeat=1,job=i+1)
                self.session_label.text=f"{i+1}/{state['total']} | {job['direction']} {job['controller']} | {pose} | {kg} kg each | {job['speed']} m/s"
                if i>initial:
                    eta=(time.monotonic()-started)*(state["total"]-i)/(i-initial)
                    self.session_label.text+=f" | ETA {eta/60:.1f} min"
                print("[AUTO]",self.session_label.text)
                self.start(job)
                tr=self.trial
                if not tr:
                    raise RuntimeError(self.status.text)
                last,stamp=0,time.monotonic()
                while not tr.done and not self.abort:
                    await tick()
                    if len(tr.rows)!=last:
                        last,stamp=len(tr.rows),time.monotonic()
                    if time.monotonic()-stamp>90:
                        raise RuntimeError("No physics progress for 90 seconds")
                if self.abort:
                    break
                result=json.loads((tr.folder/"summary.json").read_text())
                status=result["status"]
                if status=="INTERRUPTED":
                    break
                if status=="ERROR" or (tr.folder/"export_error.txt").exists():
                    raise RuntimeError(result.get("detail","Check export_error.txt"))
                if status=="COMPLETE":
                    required=["inertia_local.npy","links.npz","samples.csv","joints_SI.csv","stability.csv","RIGID_BODY_REGISTRY.csv","JOINT_LIMIT_REGISTRY.csv"]
                    required+=["jerk.csv","drive.csv","wheels.csv","joint_efforts.csv","contact_points.csv","link_wrench.csv","contact_summary.json","zmp_vs_cop.csv"]
                    if getattr(self,"elec",None):required+=["motor_estimates.csv","motor_estimates.json"]
                    quality=json.loads((tr.folder/"contact_summary.json").read_text())
                    if quality["warnings"]:
                        print("[V7 DATA CHECK]",quality["warnings"])
                        if i==0:raise RuntimeError("First trial data check: "+str(quality["warnings"]))
                    for name in required:
                        if not (tr.folder/name).stat().st_size:
                            raise RuntimeError("Empty "+name)
                state["results"].append(dict(**job,status=status,path=tr.folder.relative_to(root).as_posix()))
                save()
                self.timeline.stop()
                for _ in range(120):
                    await tick()
                    if self.trial is None and self.timeline.is_stopped():
                        break
                else:
                    raise RuntimeError("Stop event timeout")
                for _ in range(5):
                    await tick()
                if self.stage!=omni.usd.get_context().get_stage():
                    raise RuntimeError("Stage changed")
        except Exception as exc:
            error=str(exc)
            import traceback
            traceback.print_exc()
        finally:
            try:
                if self.trial is not None:
                    if not self.timeline.is_stopped() and self.stage==omni.usd.get_context().get_stage():
                        self.timeline.stop()
                        await tick()
                    self.reset()
                state["last_error"]=error
                total=len(state["results"])
                ok=sum(r["status"]=="COMPLETE" for r in state["results"])
                complete=total==state["total"] and not error
                self.status.text="Writing report and ZIP..."
                save()
                def pack():
                    report(root)
                    dest=root.parent/("BrakeLab_V71_"+root.name+("" if complete else "_partial")+".zip")
                    tmp=dest.with_suffix(".part")
                    with zipfile.ZipFile(tmp,"w",zipfile.ZIP_DEFLATED,compresslevel=1) as z:
                        for f in root.rglob("*"):
                            if f.is_file() and f.name!="batch.json":
                                z.write(f,f.relative_to(root.parent))
                        z.writestr(root.name+"/batch.json",json.dumps(dict(state,finished=complete),indent=2))
                    tmp.replace(dest)
                    return dest
                dest=await asyncio.get_running_loop().run_in_executor(None,pack)
                state["finished"]=complete
                save()
                msg=("BATCH DONE" if complete else "PAUSED")+" | %d/%d COMPLETE | "%(ok,total)+error+" "+dest.name
                self.status.text=msg
                print("[AUTO]",msg,dest)
            except Exception as exc:
                self.status.text="Export failed. Resume batch: "+str(exc)
                import traceback
                traceback.print_exc()
            finally:
                self.busy=False
                self.new_session()


    def new_session(self):
        if self.busy: return
        if getattr(self,"trial",None) and not self.trial.done:
            return
        self.batch=self.folder/"brake_data_v71"/datetime.now().strftime("session_%Y%m%d_%H%M%S_%f")
        if hasattr(self,"session_label"):
            self.session_label.text=self.batch.name

    def reset(self):
        if self.trial is not None and hasattr(self,"readouts"):
            try:
                last=live_values(self.trial)
                last[0]="LAST   "+last[0]
                self.paint(last)
            except Exception as err:
                print("[DISPLAY ONLY]",repr(err))
        self.wait_steps = 0
        self.targets = None
        self.subscription = None
        self.arts = None
        self.art = self.sim = self.views = None
        if self.trial and not self.trial.done:
            self.trial.finish("INTERRUPTED")
            self.status.text = "Interrupted. Partial trace saved."
        self.trial = None
        if self.layer and self.layer.identifier in self.session.subLayerPaths:
            self.session.subLayerPaths.remove(self.layer.identifier)
        self.layer = None

    def event(self, event):
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            self.reset()

    def stop(self):
        self.abort=True
        if self.stage == omni.usd.get_context().get_stage() and not self.timeline.is_stopped():
            self.timeline.stop()
        else:
            self.reset()

    def close(self):
        self.reset()
        self.live_task.cancel()
        self.events = None
        self.window.visible = False

    def start(self,job=None):
        if self.busy and job is None: return
        if not self.timeline.is_stopped():
            self.status.text = "Press STOP / reset first."
            return
        self.reset()
        try:
            if self.stage != omni.usd.get_context().get_stage():
                raise RuntimeError("Stage changed. Reopen the test panel.")
            config = {k:m.get_value_as_float() for k,m in self.inputs.items()}
            config["pose"]=list(POSE)[self.pose.model.get_item_value_model().get_value_as_int()]
            if job is not None: config=dict(job)
            if job is None:
                config["direction"]=("FWD","REV")[self.direction.model.get_item_value_model().get_value_as_int()]
                config["controller"]=CONTROLLERS[self.ctrl.model.get_item_value_model().get_value_as_int()]
                config["speed"]=round(config["speed"],5)
            config.update(version="7.1",lift_m=.4,reserve=.05,feedback_delay_steps=6)
            if not all(0<=config[k]<=15 for k in "LR"):
                raise ValueError("Load 0-15 kg per hand")
            if (config["pose"]=="P3_side_L" and config["R"]) or (config["pose"]=="P4_side_R" and config["L"]):
                raise ValueError("Set stowed hand to 0 kg for one-arm tests")
            group="{direction}_{pose}_L{L:g}_R{R:g}_{controller}_v{speed:g}_d{decel:g}_T{torque:g}_S{shoulder:g}".format(**config)
            self.trial=self.Trial(self.batch/group,config,"Isaac Sim",self.sensor)
            self.trial.frames=[]
            if job is None or self.switch_live:
                self.show_live(True)
                self.switch_live=False
            self.layer = Sdf.Layer.CreateAnonymous("BrakeTrial.usda")
            self.session.subLayerPaths.insert(0, self.layer.identifier)
            with Usd.EditContext(self.stage, self.layer):
                self.required_rate=self.batch_state.get("physics_hz") if job is not None else None
                requested=self.required_rate or 180
                config["requested_Hz"]=requested
                scene=self.stage.GetPrimAtPath("/PhysicsScene")
                if not scene or not scene.IsA(UsdPhysics.Scene):
                    raise RuntimeError("Expected Brake30 /PhysicsScene")
                attr=scene.GetAttribute("physxScene:timeStepsPerSecond")
                try:
                    from isaacsim.core.simulation_manager import PhysxScene
                    PhysxScene("/PhysicsScene").set_steps_per_second(requested)
                    method="PhysxScene.set_steps_per_second"
                except Exception as err:
                    print("[V7.1] Wrapper unavailable:",err)
                    if not attr.Set(requested):raise RuntimeError("Cannot set PhysX rate")
                    method="USD physxScene:timeStepsPerSecond"
                self.rate_label.text=f"Checking physics before motion. Requested {requested} Hz"
                print("[V7.1]",method,"requested",requested,"USD",attr.Get())
                config["rate_api"]=method
                for side in ("left", "right"):
                    self.limit(f"{self.sensor.CHASSIS}/{side}_drive_wheel_link/{side}_wheel_joint",
                               config["torque"])
                for side,palm in zip(("L","R"),self.sensor.BODIES[4:]):
                    self.limit("/World/AGV_configured_v66/CustomRobot_v3/Physics/arm_joint1_"+side,
                               config["shoulder"])
                configure(self.stage,self.sensor,config,self.original)
                self.wheel_paths=self.instrument["prepare"](self.stage)
                config["electrical_model"]=self.elec
                config["jerk_limit"]=config["decel"]**2/config["speed"]
                self.trial.cfg=config
                self.trial.write_summary("RUNNING")
            self.status.text = "Settling, then automatic acceleration and braking..."
            self.subscription = omni.physx.get_physx_interface().subscribe_physics_on_step_events(
                self.post_step, False, 20)
            self.timeline.play()
        except Exception as exc:
            self.status.text = str(exc)
            print("[BRAKE] Setup failed:", exc)
            self.reset()

    def limit(self, path, value):
        drive = UsdPhysics.DriveAPI(self.stage.GetPrimAtPath(path), "angular")
        attr = drive.GetMaxForceAttr()
        if not attr.Set(value) or not math.isclose(attr.Get(), value, rel_tol=1e-5):
            raise RuntimeError("Cannot override torque at "+path)

    def connect(self):
        from isaacsim.core.simulation_manager import SimulationManager
        self.sim = SimulationManager.get_physics_simulation_view()
        if self.sim is None:
            self.wait_steps += 1
            if self.wait_steps > 180:
                raise RuntimeError("SimulationManager has no physics view after 180 steps")
            self.status.text = "Waiting for PhysX..."
            return False
        self.views = [self.sim.create_rigid_body_view(p) for p in self.sensor.BODIES]
        self.art = self.sim.create_articulation_view(self.sensor.BODIES[0])
        upper = self.sim.create_articulation_view(self.sensor.TURRET.rsplit("/",1)[0])
        if upper.count != 1:
            raise RuntimeError("Upper body articulation missing")
        shoulder_ids = [list(upper.shared_metatype.dof_names).index("arm_joint1_"+s) for s in ("L","R")]
        if not np.allclose(self.host(upper.get_dof_max_forces())[0,shoulder_ids], self.trial.cfg["shoulder"]):
            raise RuntimeError("PhysX shoulder limits differ from panel settings")
        if self.art.count!=1 or any(v.count!=1 for v in self.views):
            raise RuntimeError("Check body paths / articulation root")
        names = list(self.art.shared_metatype.dof_names)
        self.ids = [names.index(name) for name in ("right_wheel_joint","left_wheel_joint")]
        self.idx = np.array([0],dtype=np.uint32)
        raw = self.art.get_dof_velocity_targets()
        self.kind = "torch" if hasattr(raw,"detach") else "warp" if hasattr(raw,"numpy") else "numpy"
        self.device = getattr(raw,"device",None)
        self.targets = np.array(self.host(raw),dtype=np.float32,copy=True)
        print("[BRAKE v7.1] PhysX connected", self.kind, self.device, self.ids)
        self.status.text = "PhysX connected. Settling..."
        self.arts=[self.art,upper]
        self.trial.registry=[]
        for art in self.arts:
            names=list(art.shared_metatype.link_names)
            masses=self.host(art.get_masses())[0].reshape(-1)
            com=self.host(art.get_coms())[0].reshape(len(names),-1)
            for name,m,c in zip(names,masses,com):
                self.trial.registry.append((str(name),float(m),*map(float,c[:3])))
                if name in ("palm_link_L","palm_link_R") and abs(m-.160421-self.trial.cfg[name[-1]])>.001:
                    raise RuntimeError("Payload mismatch "+name)
        tr=self.trial
        tr.joints=[]
        tr.joint_names=[]
        with (tr.folder/"JOINT_LIMIT_REGISTRY.csv").open("w",newline="") as file:
            writer=csv.writer(file)
            writer.writerow(["assembly","joint","lower_SI","upper_SI","drive_limit_SI"])
            for label,art in zip(["base","upper"],self.arts):
                limits=self.host(art.get_dof_limits())[0].reshape(-1,2)
                caps=self.host(art.get_dof_max_forces())[0]
                for joint,lim,cap in zip(art.shared_metatype.dof_names,limits,caps):
                    writer.writerow([label,joint,*lim,cap])
                    tr.joint_names.append(label+"_"+joint)
        self.trial.inertia=np.concatenate([self.host(a.get_inertias())[0].reshape(-1,3,3).transpose(0,2,1) for a in self.arts]).copy()
        self.trial.meter=self.instrument["Meter"](self,tr)
        monitor_wheels(tr)
        self.trial.registry_ready=True
        if not np.allclose(self.host(self.art.get_dof_max_forces())[0,self.ids],self.trial.cfg["torque"]):
            raise RuntimeError("PhysX wheel torque limits differ from panel settings")

        return True

    @staticmethod
    def host(x):
        if hasattr(x,"detach"):
            return x.detach().cpu().numpy()
        return x.numpy() if hasattr(x,"numpy") else np.asarray(x)

    def command(self, speed):
        self.targets[0,self.ids] = -sign(self.trial.cfg)*speed/.08
        data, indices = self.targets, self.idx
        if self.kind == "warp":
            import warp as wp
            data = wp.array(data, dtype=wp.float32, device=self.device)
            indices = wp.array(indices, dtype=wp.uint32, device=self.device)
        elif self.kind == "torch":
            import torch
            data = torch.as_tensor(data,device=self.device)
            indices = torch.as_tensor(indices.astype(np.int32),device=self.device)
        self.art.set_dof_velocity_targets(data,indices)

    def post_step(self, dt):
        if not self.trial or self.trial.done:
            return
        try:
            if self.stage != omni.usd.get_context().get_stage():
                raise RuntimeError("Stage changed")
            dt=float(dt)
            stats=self.trial.timing
            if dt==0:
                stats["zero_callbacks"]+=1
                if stats["zero_callbacks"]==1:print("[V7.1] Zero-duration callback ignored")
                return
            if not 0<dt<.02:
                raise RuntimeError(f"Invalid physics dt={dt!r}s after {len(self.trial.rows)} samples")
            if self.art is None and not self.connect():
                return
            if "actual_Hz" not in stats:
                hz=stable_rate(stats,dt,self.required_rate)
                if hz is None:
                    self.command(0.)
                    return
                stats["actual_Hz"]=hz
                if self.busy:
                    self.batch_state["physics_hz"]=hz
                self.trial.cfg.update(actual_Hz=hz,feedback_delay_ms=6000/hz)
                self.trial.write_summary("RUNNING")
                self.rate_label.text=f"Measured {hz} Hz | ZMP delay {6000/hz:.1f} ms"
                print("[V7.1]",self.rate_label.text,"| USD",self.stage.GetPrimAtPath("/PhysicsScene").GetAttribute("physxScene:timeStepsPerSecond").Get())
            hz=stats["actual_Hz"]
            if abs(dt*hz-1)>.05:
                raise RuntimeError(f"Physics changed after lock: {hz} Hz, dt={dt:.9g}s. Stopping to avoid mixed rates.")
            stats["positive_steps"]+=1
            stats["elapsed_s"]+=dt
            stats["min_s"]=min(stats["min_s"] or dt,dt)
            stats["max_s"]=max(stats["max_s"] or dt,dt)
            stats["mean_Hz"]=stats["positive_steps"]/stats["elapsed_s"]
            if not math.isclose(dt,1./hz,rel_tol=.001):
                stats["off_nominal"]+=1
                if stats["off_nominal"]<=3:
                    print(f"[V7.1] step {stats['positive_steps']} dt={dt:.9g}s; using actual step")
            if stats["positive_steps"]==1 or stats["positive_steps"]==hz:
                print("[V7.1] physics",stats)
            poses = [self.sensor.vector(v.get_transforms()) for v in self.views]
            wheels = self.host(self.art.get_dof_velocities())[0,self.ids].astype(float).tolist()
            self.trial.frames.append(np.concatenate([self.host(a.get_link_transforms())[0] for a in self.arts]).copy())
            self.trial.joints.append(np.concatenate([self.host(a.get_dof_positions())[0] for a in self.arts]).copy())
            self.trial.meter.sample(self.trial.t+dt,float(dt))
            phase = self.trial.phase
            speed = self.trial.record(dt,poses,wheels)
            self.command(speed)
            if self.trial.done:
                import json
                result = json.loads((self.trial.folder/"summary.json").read_text())
                message = result["status"]
                if message=="COMPLETE":
                    message += (f" | {result['stopping_distance_m']:.3f} m | "
                                f"{result['mean_decel_m_s2']:.3f} m/s^2 | "
                                f"pitch p-p {result['pitch_deg']['braking_pp']:.3f} deg")
                if (self.trial.folder/"export_error.txt").exists():
                    message += " | CHECK export_error.txt"
                self.status.text = message + ". STOP / reset before next run."
            elif self.trial.phase!=phase:
                self.status.text = self.trial.phase
        except Exception as exc:
            import traceback
            traceback.print_exc()
            try:
                if self.art is not None and self.targets is not None:
                    self.command(0.)
            finally:
                self.trial.finish("ERROR",detail=str(exc))
                self.status.text = str(exc)
                self.timeline.stop()


def main():
    stage = omni.usd.get_context().get_stage()
    if not stage or Path(stage.GetRootLayer().realPath).name!="Brake30.usda":
        raise RuntimeError("Open Brake30.usda in the extracted test folder.")
    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Press timeline Stop first.")
    wheels = [p for p in stage.Traverse() if p.GetName()=="wheel_contact_collider"
              and str(p.GetPath()).startswith("/World/AGV_configured_v66/TZAGV_B02_vendor_v4/")]
    if len(wheels)!=6:
        raise RuntimeError("Expected six wheel colliders in the Method A scene.")
    for wheel in wheels:
        caster = "caster" in str(wheel.GetPath())
        path = "/World/WardTireTest/"+("Caster_A" if caster else "Drive_A")
        if wheel.GetRelationship("material:binding:physics").GetTargets()!=[Sdf.Path(path)]:
            raise RuntimeError("Wrong wheel material on "+str(wheel.GetPath()))
    for path in ("/World/ActionGraph","/World/LocalROSDrive"):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsActive():
            raise RuntimeError("Active command graph: "+path)
    if any(p.GetName().startswith("WardROS") for p in stage.GetPrimAtPath("/World").GetChildren()):
        raise RuntimeError("Reopen this test scene without the T35 launcher.")
    old = getattr(builtins,"_ward_brake_panel",None)
    if old:
        if getattr(old,"busy",False): raise RuntimeError("Batch still active")
        old.close()
    builtins._ward_brake_panel = BrakePanel(stage)
    print("[BRAKE v7.1] Panel ready. Stopped. Review settings before AUTO 72.")


if __name__=="__main__":
    main()


