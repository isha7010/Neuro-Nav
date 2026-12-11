from __future__ import annotations
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk, ImageDraw, ImageFilter
import numpy as np, math, time
from .core import *
from .controllers import CONTROLLERS, create_controller, tick_controller

BG="#07100d"; PANEL="#0d1a15"; TEXT="#e9f2ec"; MUTED="#91a79a"; ACCENT="#c6f24e"; RED="#ff6565"; CYAN="#55d6ff"

class NeuroNavApp(tk.Tk):
    def __init__(self):
        super().__init__(); self.title("NeuroNav — Neuromorphic Navigation Lab"); self.geometry("1480x900"); self.configure(bg=BG)
        self.running=False; self.step_index=0; self.scenario_name=tk.StringVar(value="Obstacle Ahead"); self.vehicle=tk.StringVar(value="rover"); self.precision=tk.StringVar(value="FP32"); self.speed=tk.DoubleVar(value=3.2); self.controller=tk.StringVar(value="baseline")
        self.sc=None; self.robot=None; self.nav=None; self.records=[]; self.last_info=None; self.trail=[]
        self._build(); self.reset()

    def _build(self):
        top=tk.Frame(self,bg=BG,height=68); top.pack(fill="x",padx=20,pady=(15,8))
        tk.Label(top,text="NEURONAV",font=("Segoe UI",24,"bold"),fg=TEXT,bg=BG).pack(side="left")
        tk.Label(top,text="  EVENT-DRIVEN SNN  /  DIGITAL NAVIGATION TWIN",font=("Consolas",10),fg=MUTED,bg=BG).pack(side="left",pady=10)
        body=tk.Frame(self,bg=BG); body.pack(fill="both",expand=True,padx=20,pady=8)
        left=tk.Frame(body,bg=PANEL,width=330); left.pack(side="left",fill="y",padx=(0,12)); left.pack_propagate(False)
        center=tk.Frame(body,bg=BG); center.pack(side="left",fill="both",expand=True)
        right=tk.Frame(body,bg=PANEL,width=350); right.pack(side="right",fill="y",padx=(12,0)); right.pack_propagate(False)
        self._controls(left); self._arena(center); self._telemetry(right)

    def _controls(self,p):
        tk.Label(p,text="SIMULATION CONTROL",font=("Consolas",11,"bold"),fg=ACCENT,bg=PANEL).pack(anchor="w",padx=18,pady=(18,10))
        self._label(p,"Environment")
        cb=ttk.Combobox(p,textvariable=self.scenario_name,values=SCENARIOS,state="readonly",font=("Segoe UI",10)); cb.pack(fill="x",padx=18); cb.bind("<<ComboboxSelected>>",lambda e:self.reset())
        self._label(p,"Vehicle")
        row=tk.Frame(p,bg=PANEL); row.pack(fill="x",padx=18)
        for v in ["rover","drone"]: tk.Radiobutton(row,text=v.title(),value=v,variable=self.vehicle,command=self.reset,fg=TEXT,bg=PANEL,selectcolor="#18291f",activebackground=PANEL,activeforeground=TEXT).pack(side="left",padx=(0,12))
        self._label(p,"Weight precision")
        row=tk.Frame(p,bg=PANEL); row.pack(fill="x",padx=18)
        for v in ["FP32","INT8"]: tk.Radiobutton(row,text=v,value=v,variable=self.precision,command=self.reset,fg=TEXT,bg=PANEL,selectcolor="#18291f",activebackground=PANEL,activeforeground=TEXT).pack(side="left",padx=(0,12))
        self._label(p,"Navigation controller")
        ttk.Combobox(p,textvariable=self.controller,values=CONTROLLERS,state="readonly").pack(fill="x",padx=18)
        self._label(p,"Robot speed")
        tk.Scale(p,from_=1.0,to=6.0,resolution=.1,orient="horizontal",variable=self.speed,showvalue=True,bg=PANEL,fg=TEXT,highlightthickness=0,troughcolor="#20362a",activebackground=ACCENT).pack(fill="x",padx=12)
        btn=tk.Frame(p,bg=PANEL); btn.pack(fill="x",padx=18,pady=12)
        for txt,cmd in [("▶  RUN",self.run),("Ⅱ  PAUSE",self.pause),("↻  RESET",self.reset),("STEP",self.step)]:
            tk.Button(btn,text=txt,command=cmd,bg=ACCENT if txt.startswith("▶") else "#14241c",fg="#07100d" if txt.startswith("▶") else TEXT,relief="flat",font=("Segoe UI",9,"bold"),padx=8,pady=9).pack(fill="x",pady=3)
        self._label(p,"Live SNN pipeline")
        for s in ["1  SENSOR RAY CAST", "2  SPIKE ENCODER", "3  SYNAPSE ENGINE", "4  LIF NEURON CORE", "5  CONTROL UNIT", "6  MOTION / COLLISION"]:
            tk.Label(p,text=s,font=("Consolas",9),fg=MUTED,bg=PANEL).pack(anchor="w",padx=18,pady=3)
        self.status=tk.Label(p,text="READY",font=("Consolas",10,"bold"),fg=ACCENT,bg=PANEL); self.status.pack(anchor="w",padx=18,pady=18)

    def _label(self,p,t): tk.Label(p,text=t.upper(),font=("Consolas",8),fg=MUTED,bg=PANEL).pack(anchor="w",padx=18,pady=(12,5))
    def _arena(self,p):
        self.canvas=tk.Canvas(p,bg="#0a1510",highlightthickness=1,highlightbackground="#294035"); self.canvas.pack(fill="both",expand=True)
        self.canvas.bind("<Button-1>",self.add_obstacle)
    def _telemetry(self,p):
        tk.Label(p,text="LIVE NEUROMORPHIC TELEMETRY",font=("Consolas",11,"bold"),fg=ACCENT,bg=PANEL).pack(anchor="w",padx=18,pady=(18,12))
        self.decision=tk.Label(p,text="FORWARD",font=("Segoe UI",24,"bold"),fg=ACCENT,bg=PANEL); self.decision.pack(anchor="w",padx=18,pady=5)
        self.info=tk.Label(p,text="",justify="left",anchor="nw",font=("Consolas",9),fg=TEXT,bg=PANEL); self.info.pack(fill="x",padx=18,pady=12)
        self.spike=tk.Label(p,text="SPIKE COUNTS\n",justify="left",anchor="nw",font=("Consolas",9),fg=CYAN,bg=PANEL); self.spike.pack(fill="x",padx=18,pady=5)
        self.mem=tk.Label(p,text="MEMBRANE STATE\n",justify="left",anchor="nw",font=("Consolas",9),fg="#d6a7ff",bg=PANEL); self.mem.pack(fill="x",padx=18,pady=5)
        self.tip=tk.Label(p,text="Click the arena to add a rock. Scenarios create physical obstacles; sensors are never hard-coded.",wraplength=300,justify="left",fg=MUTED,bg=PANEL,font=("Segoe UI",9)); self.tip.pack(side="bottom",anchor="w",padx=18,pady=20)

    def reset(self):
        self.running=False; self.sc=scenario(self.scenario_name.get()); self.robot=Robot(*self.sc.start,vehicle=self.vehicle.get()); self.robot.speed=self.speed.get(); 
        try:
            self.nav=create_controller(self.controller.get(),self.vehicle.get(),self.precision.get())
        except (FileNotFoundError,ValueError) as exc:
            from tkinter import messagebox
            messagebox.showerror("Controller unavailable",str(exc))
            self.controller.set("baseline")
            self.nav=create_controller("baseline",self.vehicle.get(),self.precision.get())
        self.records=[]; self.trail=[]; self.step_index=0; self.last_info=None; self.status.config(text="READY"); self.render()
    def run(self):
        if self.running:return
        self.running=True; self._loop()
    def pause(self): self.running=False; self.status.config(text="PAUSED")
    def step(self): self._tick(); self.render()
    def _loop(self):
        if not self.running:return
        self._tick(); self.render(); self.after(45,self._loop)
    def _tick(self):
        self.robot.speed=self.speed.get()
        action,info,d,blocked,reached=tick_controller(self.nav,self.robot,self.sc,.16)
        ga,gd=goal_bearing(self.robot,self.sc.goal)
        info['final_action']=action; self.last_info=info; self.trail.append((self.robot.x,self.robot.y)); self.step_index+=1
        self.records.append((self.step_index,d,ga,gd,action,info)); self.status.config(text=f"RUNNING  t={self.step_index:04d}")
        if reached: self.running=False; self.status.config(text="GOAL REACHED")

    def add_obstacle(self,e):
        # map canvas coordinates into world
        cw,ch=max(self.canvas.winfo_width(),1),max(self.canvas.winfo_height(),1); x=e.x/cw*W; y=e.y/ch*H
        self.sc.obstacles.append(Obstacle(x,y,3.2,"rock")); self.render()

    def terrain(self,w,h):
        rng=np.random.default_rng(42); arr=np.zeros((h,w,3),dtype=np.float32); base=np.array([45,67,45],float); noise=rng.normal(0,9,(h,w,1)); arr[:]=base+noise
        # smooth patches
        im=Image.fromarray(np.uint8(np.clip(arr,0,255))).filter(ImageFilter.GaussianBlur(5)); d=ImageDraw.Draw(im,'RGBA')
        for _ in range(250):
            x=rng.integers(0,w); y=rng.integers(0,h); r=rng.integers(2,10); col=(25,40,25,rng.integers(15,50)); d.ellipse((x-r,y-r,x+r,y+r),fill=col)
        return im

    def _world(self,x,y,cw,ch): return x/W*cw,y/H*ch
    def render(self):
        cw,ch=max(self.canvas.winfo_width(),900),max(self.canvas.winfo_height(),650)
        im=self.terrain(cw,ch); d=ImageDraw.Draw(im,'RGBA')
        # path / goal glow
        gx,gy=self._world(self.sc.goal.x,self.sc.goal.y,cw,ch); r=self.sc.goal.radius*cw/W
        for rr in [r*2.8,r*2.1,r*1.5]: d.ellipse((gx-rr,gy-rr,gx+rr,gy+rr),fill=(198,242,78,18),outline=(198,242,78,35),width=2)
        d.ellipse((gx-r,gy-r,gx+r,gy+r),fill=(198,242,78,100),outline=(235,255,190,230),width=2)
        # obstacles
        for o in self.sc.obstacles:
            x,y=self._world(o.x,o.y,cw,ch); sx=o.w*cw/W; sy=o.h*ch/H
            if o.kind in {"wall","gate"}:
                d.rounded_rectangle((x-sx/2,y-sy/2,x+sx/2,y+sy/2),radius=8,fill=(52,56,54,245),outline=(180,192,185,180),width=2)
                for yy in np.linspace(y-sy/2+8,y+sy/2-8,3): d.line((x-sx/2+6,yy,x+sx/2-6,yy),fill=(110,118,112,100),width=2)
            elif o.kind=="tree":
                rr=o.r*cw/W; d.ellipse((x-rr*.35,y-rr*.35,x+rr*.35,y+rr*.7),fill=(75,48,28,230)); d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=(27,68,35,255),outline=(92,130,75,210),width=2); d.ellipse((x-rr*.6,y-rr*.8,x+rr*.2,y-rr*.1),fill=(118,155,78,100))
            elif o.kind=="vehicle":
                rr=o.r*cw/W; d.rounded_rectangle((x-rr*1.4,y-rr*.75,x+rr*1.4,y+rr*.75),radius=6,fill=(44,47,53,255),outline=(214,220,224,180),width=2); d.rectangle((x-rr*.8,y-rr*.55,x+rr*.8,y+rr*.1),fill=(95,135,150,180)); d.ellipse((x-rr*1.1,y-rr*.9,x-rr*.65,y-rr*.45),fill=(20,20,20,255)); d.ellipse((x+rr*.65,y-rr*.9,x+rr*1.1,y-rr*.45),fill=(20,20,20,255))
            else:
                rr=o.r*cw/W
                d.ellipse((x-rr*1.2,y-rr*1.2,x+rr*1.2,y+rr*1.2),fill=(20,24,20,90))
                d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=(91,82,72,255),outline=(174,164,145,220),width=2); d.ellipse((x-rr*.55,y-rr*.65,x+rr*.35,y+rr*.15),fill=(165,153,132,120))
        # trail
        if len(self.trail)>1:
            pts=[self._world(x,y,cw,ch) for x,y in self.trail[-250:]]; d.line(pts,fill=(198,242,78,100),width=2)
        # sensors
        if self.robot:
            dists=sense(self.robot,self.sc.obstacles)
            for dist,rel,col in zip(dists,SENSOR_ANGLES,[(85,214,255),(85,214,255),(255,235,120),(85,214,255),(85,214,255)]):
                a=self.robot.angle+rel; x,y=self._world(self.robot.x,self.robot.y,cw,ch); ex,ey=self._world(self.robot.x+dist*math.cos(a),self.robot.y+dist*math.sin(a),cw,ch); d.line((x,y,ex,ey),fill=(*col,110),width=2)
            x,y=self._world(self.robot.x,self.robot.y,cw,ch); scale=cw/W
            if self.vehicle.get()=="rover":
                rr=3.0*scale; d.ellipse((x-rr*1.35,y-rr*1.35,x+rr*1.35,y+rr*1.35),fill=(0,0,0,100)); d.rounded_rectangle((x-rr,y-rr*.7,x+rr,y+rr*.7),radius=7,fill=(255,62,163,255),outline=(255,190,225,230),width=2); d.rectangle((x-rr*.65,y-rr*.45,x+rr*.55,y+rr*.25),fill=(96,132,142,210)); d.ellipse((x-rr*.28,y-rr*.28,x+rr*.28,y+rr*.28),fill=(210,235,228,220));
            else:
                rr=3.4*scale; d.ellipse((x-rr,y-rr,x+rr,y+rr),fill=(0,0,0,100)); d.ellipse((x-rr*.7,y-rr*.7,x+rr*.7,y+rr*.7),fill=(55,61,66,255),outline=(225,235,232,220),width=2); d.line((x-rr*1.4,y-rr*1.4,x+rr*1.4,y+rr*1.4),fill=(200,210,208,220),width=2); d.line((x+rr*1.4,y-rr*1.4,x-rr*1.4,y+rr*1.4),fill=(200,210,208,220),width=2)
            hx=x+math.cos(self.robot.angle)*8*scale; hy=y+math.sin(self.robot.angle)*8*scale; d.ellipse((hx-3,hy-3,hx+3,hy+3),fill=(198,242,78,240))
        self.photo=ImageTk.PhotoImage(im); self.canvas.delete("all"); self.canvas.create_image(0,0,image=self.photo,anchor="nw")
        self._update_labels()

    def _update_labels(self):
        if not self.last_info:
            self.info.config(text=f"Controller: {self.controller.get()}\nScenario: {self.sc.name}\nVehicle: {self.vehicle.get()}\nPrecision: {self.precision.get()}\n\nAwaiting simulation step…"); return
        d=sense(self.robot,self.sc.obstacles); ga,gd=goal_bearing(self.robot,self.sc.goal); a=self.last_info.get('final_action',self.last_info['action']); c=self.last_info['counts']
        self.decision.config(text=a,fg=ACCENT if a=="FORWARD" else (CYAN if a in {"LEFT","RIGHT"} else RED))
        self.info.config(text=f"Controller   {self.controller.get()}\nSNN proposal {self.last_info.get('snn_action','—')}\nOverride     {self.last_info.get('override_reason','baseline control')}\nScenario     {self.sc.name}\nVehicle      {self.vehicle.get().upper()}\nPrecision    {self.precision.get()}\n\nLF   {d[0]:5.1f} cm\nL    {d[1]:5.1f} cm\nC    {d[2]:5.1f} cm\nR    {d[3]:5.1f} cm\nRF   {d[4]:5.1f} cm\n\nGoal dist    {gd:5.1f} cm\nGoal bearing {math.degrees(ga):5.1f}°\nRobot pose   ({self.robot.x:4.1f}, {self.robot.y:4.1f})")
        self.spike.config(text=f"SPIKE COUNTS\nLEFT       {int(c[0]):3d}\nFORWARD    {int(c[1]):3d}\nRIGHT      {int(c[2]):3d}\nREVERSE    {int(c[3]):3d}")
        self.mem.config(text="MEMBRANE STATE\n"+"\n".join(f"N{i+1}          {v:6.3f}" for i,v in enumerate(self.last_info['traces'][-1])))

def main(): NeuroNavApp().mainloop()
if __name__=='__main__': main()
