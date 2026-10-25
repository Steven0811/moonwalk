"""Kinematic animation of the quasi-static gait for the best geometry of each v2 foot concept (+ v1 reference).

    conda run -n cad python cad/v2/analysis/animate_concepts.py cad/v2/out/analysis/v2_concepts_gait.gif

Not physics: each frame is the equilibrium pose of the phase-1 analysis (GaitModel.pose) at that time, with the
hip height and pelvis keyframes derived by sizing_report.evaluate. The geometries are the best ones in
out/concept_report.md (2026-10-25). Two 4-s cycles, 12 fps; the robot moves back by step/2 per half cycle.
"""
import io
import os
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
from model import load, variant
from gait import GaitModel
from sizing_report import evaluate
from statics import _ray_extent
C="robot.geometry.foot.concepts."
panels=[("fwheel","F: wheels under the ball",{C+"common.toe_length":62.,C+"common.toe_pad.length":18.,C+"fwheel.axle_y":4.,C+"common.heel_clearance":0.}),
        ("fpad","F: PTFE pad under the ball",{C+"common.toe_length":56.,C+"common.toe_pad.length":18.,C+"fpad.front":14.,C+"common.heel_clearance":1.5}),
        ("sole","S: whole flat sole",{C+"common.toe_length":62.,C+"common.toe_pad.length":12.,C+"sole.front":29.}),
        ("wheel","v1 reference: heel-side wheels",{})]
models=[]
for v,name,ov in panels:
    r=evaluate(ov,v); rb,gb=variant(*load(),**ov); gm=GaitModel(rb,gb,v); gm.H=r["H"]
    models.append((v,name,gm,np.array(r["pelvis"]),r["ok"] and True))
T=4.0; fps=12; n=int(2*T*fps)
frames=[]
for f in range(n):
    tt=f/fps; hidx=int(tt//(T/2)); u=(tt%(T/2))/(T/2)
    fig,axs=plt.subplots(1,4,figsize=(13.6,4.0))
    for a,(v,name,gm,pel,ok) in zip(axs,models):
        s=gm.pose(u,pel,hidx%2); off=-hidx*gm.s/2
        fg=gm.fg
        for lg in s.legs:
            col="tab:blue" if lg.x<0 else "tab:orange"
            hip=lg.hip+np.array([off,0]); an=lg.ankle+np.array([off,0])
            knee=hip+np.array([np.sin(lg.qh),-np.cos(lg.qh)])*gm.leg.L1
            a.plot([hip[0],knee[0],an[0]],[hip[1],knee[1],an[1]],"-o",color=col,ms=3,lw=2)
            R=np.array([[np.cos(lg.pitch),-np.sin(lg.pitch)],[np.sin(lg.pitch),np.cos(lg.pitch)]])
            heel_on=fg.slider=="patch" and fg.patch_rear<=-fg.heel+1e-9
            pts=[(-fg.heel,-fg.h+(0 if heel_on else fg.heel_clear)),tuple(fg.pad_rear),tuple(fg.pad_tip),(fg.toe,0.),(0.,0.),(-fg.heel,0.)]
            P=np.array([an+R@np.array(p) for p in pts+pts[:1]]); a.plot(P[:,0],P[:,1],color=col,lw=1)
            if fg.slider=="wheel":
                c=an+R@np.array([fg.wheel_y,-fg.h+fg.wheel_r]); a.add_patch(plt.Circle(c,fg.wheel_r,fill=False,color=col,lw=1.2))
            else:
                Sg=np.array([an+R@np.array([y,-fg.h]) for y in (fg.patch_rear,fg.sole_front)]); a.plot(Sg[:,0],Sg[:,1],color=col,lw=3,alpha=0.6)
        com=s.com; m=min(s.margin["fore_aft"],s.margin["lateral"]) if s.margin else -1e3
        ext=_ray_extent(s.hull,com[:2],1) if len(s.hull)>=3 else None
        good=m>=10
        if ext: a.plot([ext[0]+off,ext[1]+off],[-2,-2],color="tab:green" if good else "tab:red",lw=5,alpha=0.7,solid_capstyle="butt")
        a.plot(com[1]+off,com[2],"k+",ms=10,mew=2); a.plot([com[1]+off]*2,[com[2],-2],"k:",lw=0.8)
        a.axhline(0,color="k",lw=0.8)
        for gx in range(-120,80,20): a.plot([gx,gx],[-6,0],color="0.75",lw=0.8)
        a.set_xlim(-130,90); a.set_ylim(-10,200); a.set_aspect("equal"); a.set_xticks([]); a.set_yticks([])
        a.set_title(name+("" if ok else "  (fails)"),fontsize=9.5)
        a.text(-125,188,f"{s.phase}",fontsize=8.5); a.text(-125,176,f"worst margin now {m:.1f} mm" if m>-100 else "CoM outside",fontsize=8.5,color="tab:green" if good else "tab:red")
    fig.suptitle(f"cad v2 foot concepts — kinematic animation of the quasi-static gait analysis (not physics), 4 s cycle, step 40 mm   t = {tt:4.2f} s   (blue = left, orange = right; bar = support range under the CoM, green ≥ 10 mm)",fontsize=8.8)
    fig.tight_layout(rect=(0,0,1,0.94))
    buf=io.BytesIO(); fig.savefig(buf,format="png",dpi=78); plt.close(fig); buf.seek(0)
    frames.append(Image.open(buf).convert("RGB").quantize(colors=64,method=Image.Quantize.MEDIANCUT,dither=Image.Dither.NONE))
out=sys.argv[1]
frames[0].save(out,save_all=True,append_images=frames[1:],duration=int(1000/fps),loop=0,optimize=True)
import os; print(out, os.path.getsize(out)/1e6, "MB", len(frames), frames[0].size)
frames[30].convert("RGB").save(out.replace(".gif","_frame.png"))
