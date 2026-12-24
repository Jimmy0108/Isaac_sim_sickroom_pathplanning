"""BrakeLab V6. Force readings are simulation results. World Z up, floor z=0."""
import csv, json, math, runpy
from pathlib import Path
import numpy as np

FLOOR="/World/Colider_01/floor"
def prepare(stage):
    from pxr import PhysxSchema
    wheels=sorted(str(p.GetParent().GetPath()) for p in stage.Traverse()
                  if p.GetName()=="wheel_contact_collider" and str(p.GetPath()).startswith("/World/AGV_configured_v66/TZAGV_B02_vendor_v4/"))
    if len(set(wheels))!=6 or len(wheels)!=6: raise RuntimeError("Need six distinct wheel bodies")
    for path in wheels:
        api=PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(path))
        api.CreateThresholdAttr().Set(0.)
    return wheels

def sliced(raw,host):
    count=int(host(raw[-2]).item())
    if count==0:return []
    first=int(host(raw[-1]).item())
    if count<0 or count>=64 or first<0 or first+count>64: raise RuntimeError("Invalid contact buffer or saturation")
    a=[host(x)[first:first+count].reshape(count,-1) for x in raw[:-2]]
    arr=np.concatenate(a,axis=1)
    if not np.isfinite(arr).all(): raise RuntimeError("Nonfinite contact data")
    return arr.tolist()

class Meter:
    def __init__(self,panel,tr):
        self.host=panel.host
        self.art=panel.arts
        self.ids=panel.ids[::-1] # USD left, right
        self.tr=tr
        self.folder=tr.folder
        self.wheels=panel.wheel_paths
        self.views=[panel.sim.create_rigid_contact_view(p,[FLOOR],64) for p in self.wheels]
        for v in self.views:
            if v.sensor_count!=1 or v.filter_count!=1: raise RuntimeError("Wheel/floor contact filter mismatch")
            if not callable(getattr(v,"get_friction_data",None)): raise RuntimeError("PhysX get_friction_data unavailable")
        self.files=[]
        self.weight=sum(r[1] for r in tr.registry)*9.81
        self.data=[]
        self.energy=np.zeros((2,2))
        self.counts=np.zeros(6,dtype=int)
        self.friction=0
        self.motor=panel.motor
        self.cfg=panel.elec
        self.meta=dict(wheels=self.wheels,floor=FLOOR,weight_N=self.weight,motor=self.cfg)
        dofs=[];links=[]
        for name,a in zip(("base","upper"),self.art):
            dofs.extend(name+"_"+k for k in a.shared_metatype.dof_names)
            links.extend(name+"_"+k for k in a.shared_metatype.link_names)
        self.meta.update(dofs=dofs,links=links)
        self.wh=self.writer("wheels","sim_s,wheel,points,contact_report,loaded_gt_1N,normal_N,vertical_N,friction_patches,fx_N,fy_N,fz_N,friction_resultant_N,cop_x_m,cop_y_m")
        self.pt=self.writer("contact_points","sim_s,wheel,kind,x_m,y_m,z_m,fx_N,fy_N,fz_N,separation_m")
        self.dv=self.writer("drive","sim_s,dt_s,usd_side,axis_Nm,rad_s,mechanical_W,positive_J,absorbed_J")
        self.jt=self.writer("joint_efforts",["sim_s"]+[n+"_"+k for k in ("effort_SI","velocity_SI") for n in dofs])
        self.jw=self.writer("link_wrench",["sim_s"]+[n+"_"+k for n in links for k in ("Fx_N","Fy_N","Fz_N","Tx_Nm","Ty_Nm","Tz_Nm")])
    def writer(self,name,header):
        f=(self.folder/(name+".csv")).open("w",newline="")
        self.files.append(f)
        w=csv.writer(f)
        w.writerow(header.split(",") if isinstance(header,str) else header)
        return w.writerow
    def sample(self,t,dt):
        def read(api):
            z=np.concatenate([self.host(getattr(a,api)()).reshape(-1) for a in self.art])
            if not np.isfinite(z).all(): raise RuntimeError("Nonfinite "+api)
            return z
        tau=read("get_dof_projected_joint_forces")
        vel=read("get_dof_velocities")
        wrench=read("get_link_incoming_joint_force")
        if len(tau)!=len(vel) or len(tau)!=len(self.meta["dofs"]) or len(wrench)!=6*len(self.meta["links"]):
            raise RuntimeError("Articulation dimensions changed")
        self.jt([t,*tau.tolist(),*vel.tolist()])
        self.jw([t,*wrench.tolist()])
        for i,j in enumerate(self.ids):
            power=float(tau[j])*float(vel[j])
            self.energy[i,int(power<0)]+=abs(power)*dt
            self.dv([t,dt,("left","right")[i],tau[j],vel[j],power,*self.energy[i]])
        total=mx=my=0.
        for i,v in enumerate(self.views):
            name=self.wheels[i].split("/")[-1]
            cp=sliced(v.get_contact_data(dt),self.host)
            fp=sliced(v.get_friction_data(dt),self.host)
            fn=fz=wx=wy=fx=fy=ftz=0.
            for force,x,y,z,nx,ny,nz,sep in cp:
                self.pt([t,name,"normal",x,y,z,force*nx,force*ny,force*nz,sep])
                w=abs(force*nz)
                fn+=abs(force);fz+=w;wx+=x*w;wy+=y*w
            for a,b,c,x,y,z in fp:
                self.pt([t,name,"friction",x,y,z,a,b,c,""])
                fx+=a;fy+=b;ftz+=c
            self.friction+=len(fp)
            self.counts[i]+=int(bool(cp))
            self.wh([t,name,len(cp),int(bool(cp)),int(fz>1),fn,fz,len(fp),fx,fy,ftz,math.hypot(fx,fy,ftz),wx/fz if fz else "",wy/fz if fz else ""])
            total+=fz;mx+=wx;my+=wy
        self.data.append((t,total,mx/total if total>1 else None,my/total if total>1 else None))
        if 3.5<t<4 and not sum(self.counts): raise RuntimeError("No wheel-floor reports before motion")
    def close(self):
        for f in self.files:f.close()
        self.views=[];self.art=None
        if self.cfg:self.motor["replay"](self.folder,self.cfg)
        self.compare()
    def compare(self):
        tr=self.tr
        errors=[];static=[];warnings=[]
        with (self.folder/"zmp_vs_cop.csv").open("w",newline="") as f:
            w=csv.writer(f)
            w.writerow("sim_s,phase,vertical_N,cop_x_m,cop_y_m,zmp_x_m,zmp_y_m,dx_mm,dy_mm,error_mm,braking".split(","))
            for i,((t,z,x,y),r) in enumerate(zip(self.data,tr.rows)):
                if 3<=t<=4:static.append(z)
                est=tr.rows[i+6] if i+6<len(tr.rows) else None
                brake=bool(tr.brake and tr.brake["sim_elapsed_s"]<=t<=(tr.stop or tr.rows[-1])["sim_elapsed_s"])
                values=[""]*5
                if est and est["estimate_sim_s"]!="" and abs(est["estimate_sim_s"]-t)<1e-5 and x is not None:
                    a,b=est["zmp_x"],est["zmp_y"]
                    dx,dy=(a-x)*1000,(b-y)*1000
                    err=math.hypot(dx,dy)
                    values=[a,b,dx,dy,err]
                    if brake:errors.append(err)
                w.writerow([t,r["phase"],z,x,y,*values,int(brake)])
        ratio=float(np.mean(static))/self.weight if static else None
        if ratio is None or abs(ratio-1)>.1:warnings.append("static load mismatch or missing")
        if not self.friction:warnings.append("no friction patches")
        if not errors:warnings.append("no synchronized braking pairs")
        if not self.counts.all():warnings.append("wheel without reports")
        if tr.brake and self.energy.sum()==0:warnings.append("no wheel work")
        self.meta.update(warnings=warnings,reported_steps=self.counts.tolist(),friction_patches=self.friction,
            static_weight_ratio=ratio,braking_pairs=len(errors),positive_absorbed_J_LR=self.energy.tolist(),
            brake_rmse_mm=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
            brake_peak_mm=max(errors,default=None))
        (self.folder/"contact_summary.json").write_text(json.dumps(self.meta,indent=2,allow_nan=False))
