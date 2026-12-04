"""Tkinter GUI, single control/I2C worker, latest-only camera preview."""
import math, queue, threading, time, json, os, csv
from dataclasses import replace
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from control_robusto import tramo
import main as M
import conos as C

class Worker:
    def __init__(self,sim=False):
        self.sim=sim; self.q=queue.Queue(); self.stop=threading.Event(); self.quit=threading.Event()
        self.snapshot={}; self.camera=None; self.mode='IDLE'; self.manual=(0,0,0); self.deadline=0.; self.m=None; self.bus=None; self.message='En espera'; self.last_scan=None; self.points=[]; self.trail=[]; self.route=list(M.RUTA); self.last_node=None; self.seq=0
        self.thread=threading.Thread(target=self.loop,daemon=True); self.thread.start()
    def cmd(self,kind,*args): self.q.put((kind,args))
    def halt(self): self.stop.set()
    def openbus(self):
        if self.bus is None:
            if self.sim:
                from simulador import BusSim
                self.bus=BusSim()
            else: self.bus=M.SMBus(M.E.I2C_BUS)
        return self.bus
    def cam(self):
        if self.camera is None:
            if self.sim:
                from simulador import CameraSim
                self.camera=M.NavegadorConos(CameraSim)
            else: self.camera=M.NavegadorConos()
        return self.camera
    def zero(self):
        if self.m is not None:
            if not self.m.detener_seguro(): self.message='PARADA NO CONFIRMADA: usar boton fisico'
            self.m.pose.set_speed({'x':0.,'y':0.,'ω':0.}); self.m.restaurar(); self.m=None
        elif self.bus is not None:
            try:
                if not M.E.send_velocity(self.bus,0,0,0): raise RuntimeError('NACK en parada')
            except Exception as e: self.message='Parada no confirmada: '+str(e)
        self.mode='IDLE'; self.deadline=0.; self.manual=(0,0,0)
    def start(self,route,initial):
        self.zero(); M.RUTA=list(route); self.route=list(route); self.trail=[]; self.points=[]; self.last_node=None
        c=self.cam(); self.m=M.Maestro(self.openbus(),initial); self.m.conos=c; self.m.parar(); self.m.iniciar_nodo(); self.ready=time.monotonic()+3.; self.mode='AUTO'; self.message='Inicio en 3 s; STOP disponible'
    def scan(self, raw=None):
        if raw is None: raw=M.E.read_turret(self.openbus())
        if raw==self.last_scan or not 45<=raw[3]<=135: return
        self.last_scan=raw; a=M.E.SIGNO_SERVO*(raw[3]-90); now=time.monotonic()
        for d,ang,name,k in zip(raw[:3],(a-90,a,a+90),('I','T','D'),(M.E.K_IZQ,M.E.K_TOF,M.E.K_DER)):
            mm=d*k*10
            if (name=='D' and raw[3]>M.E.SERVO_MAX_DER) or not (M.E.MIN_TOF_MM if name=='T' else M.E.MIN_MM)<=mm<=1500: continue
            self.points.append((now,mm,ang,name))
        self.points=[p for p in self.points[-200:] if now-p[0]<14]
    def process(self,k,a):
        if k=='camera':
            c=self.cam()
            if self.mode!='AUTO': c.aruco=False; c.analizar=True
            self.message='Camara solicitada'
        elif k=='camera_off' and self.mode!='AUTO':
            if self.camera: self.camera.cerrar(); self.camera=None
        elif k=='scan': self.scanning=a[0]; self.points=[]
        elif k=='exposure': self.cam().set_exposure(*a)
        elif k=='minlat' and self.mode=='IDLE': C.LAT_MIN=a[0]
        elif k=='start' and self.mode=='IDLE' and not self.stop.is_set(): self.start(*a)
        elif k=='manual' and self.mode in ('IDLE','MANUAL') and not self.stop.is_set():
            # expiration measured from GUI event, not dequeue
            v,deadline=a
            if deadline>time.monotonic(): self.openbus(); self.manual=v; self.deadline=deadline; self.mode='MANUAL'
        elif k=='release' and self.mode=='MANUAL': self.zero()
    def loop(self):
        self.scanning=False; last=0.; lastlog=0.; log=None
        try:
            while not self.quit.is_set():
                t=time.monotonic()
                try:
                    if self.stop.is_set():
                        self.message='DETENIDO'; self.zero(); self.stop.clear()
                        while True:
                            try: self.q.get_nowait()
                            except queue.Empty: break
                    for _ in range(20):
                        try: k,a=self.q.get_nowait()
                        except queue.Empty: break
                        self.process(k,a)
                    if self.mode=='AUTO':
                        m=self.m
                        if self.stop.is_set(): continue
                        if t<self.ready: m.parar()
                        else:
                            m.ciclo()
                            if m.terminado: self.zero(); self.message='Mision finalizada'
                        if self.m:
                            if m.i!=self.last_node: self.trail=[]; self.points=[]; self.last_node=m.i
                            if not self.trail or math.dist(self.trail[-1],(m.pose.x,m.pose.y))>10: self.trail.append((m.pose.x,m.pose.y)); self.trail=self.trail[-500:]
                    elif self.mode=='MANUAL':
                        if t>=self.deadline: self.zero(); self.message='Manual: plazo agotado'
                        else:
                            v=self.manual
                            if not M.E.send_velocity(self.bus,v[0],M.SIGNO_VY*v[1],v[2]): raise RuntimeError('NACK manual')
                    if self.scanning and t-last>=.12:
                        # same bus owner; automatic already reads on straight/ArUco
                        raw=getattr(self.m,"paquete_anterior",None) if self.m and self.m.estado in ("RECTA","ARUCO") else None
                        self.scan(raw); last=t
                    m=self.m; c=self.camera; r=c.ultimo if c else None
                    self.snapshot=dict(mode=self.mode,message=self.message,node=m.i if m else self.last_node,estado=getattr(m,'estado','-'),fase=getattr(m,'fase','-'),pose=(m.pose.x,m.pose.y,m.pose.θ) if m else (0,0,0),vel=(m.pose.vx,m.pose.vy,m.pose.ω) if m else self.manual,trail=tuple(self.trail),mem=tuple(getattr(m,'memoria',())),points=tuple(self.points),raw=self.last_scan,camera_error=c.error if c else None,exposure=c.exposure_read if c else None,vision=r[3] if r else {},gate=r[4] if r else None,age=t-r[5] if r else None,ms=(time.monotonic()-t)*1000)
                    if self.mode!='IDLE' and t-lastlog>=.2:
                        if log is None:
                            log=open('debug_robot.csv','a',newline=''); wr=csv.writer(log)
                            if log.tell()==0: wr.writerow(['monotonic','mode','node','state','phase','x','y','theta','vx','vy','w','raw','vision_ms','age'])
                        s=self.snapshot; wr.writerow([t,s['mode'],s['node'],s['estado'],s['fase'],*s['pose'],*s['vel'],s['raw'],s['vision'].get('procesamiento_ms'),s['age']]); log.flush(); lastlog=t
                except Exception as e:
                    self.message='FALLO: '+str(e); self.zero(); self.scanning=False; self.mode='FAULT'; self.snapshot=dict(mode='FAULT',message=self.message); print(self.message)
                self.quit.wait(max(.005,.1-(time.monotonic()-t)))
        finally:
            self.zero()
            if self.camera: self.camera.cerrar()
            if self.bus: self.bus.close()
            if log: log.close()

class UI:
    def __init__(self,root,sim=False):
        self.root=root; self.worker=Worker(sim); self.sim=sim; self.route=[replace(n) for n in M.RUTA]; self.held=None; self.preview=False; self.photo=None; self.last_frame=-1; self.last_draw=0
        root.title('MT9005 | '+('SIMULACION (sin hardware)' if sim else 'Control y diagnostico')); root.geometry('1060x690'); root.minsize(780,550)
        root.protocol('WM_DELETE_WINDOW',self.close); root.bind('<Escape>',lambda e:self.stop()); root.bind('<FocusOut>',self.focus_out)
        top=ttk.Frame(root,padding=6); top.pack(fill='x'); self.status=tk.StringVar(value='En espera'); ttk.Label(top,textvariable=self.status,wraplength=700).pack(side='left',fill='x',expand=True)
        tk.Button(top,text='STOP / ESC',bg='#b00020',fg='white',font=('TkDefaultFont',11,'bold'),command=self.stop).pack(side='right')
        tabs=ttk.Notebook(root); tabs.pack(fill='both',expand=True,padx=6,pady=4)
        nav=ttk.Frame(tabs,padding=6); vision=ttk.Frame(tabs,padding=6); manual=ttk.Frame(tabs,padding=6); tabs.add(nav,text='Mision y ruta'); tabs.add(vision,text='Camara y torreta'); tabs.add(manual,text='Manual')
        left=ttk.Frame(nav); left.pack(side='left',fill='y'); right=ttk.Frame(nav); right.pack(side='left',fill='both',expand=True,padx=8)
        self.startnode=tk.StringVar(value=M.NODO_INICIAL); ttk.Label(left,text='Nodo inicial').pack(anchor='w'); ttk.Combobox(left,textvariable=self.startnode,values=[n.nombre for n in self.route],state='readonly',width=23).pack(fill='x'); ttk.Button(left,text='INICIAR MISION',command=self.start).pack(fill='x',pady=5)
        self.tree=ttk.Treeview(left,columns=('deg','exp'),show='tree headings',height=13,selectmode='browse'); self.tree.heading('#0',text='Nodo'); self.tree.column('#0',width=125); self.tree.heading('deg',text='°'); self.tree.column('deg',width=55); self.tree.heading('exp',text='Exp'); self.tree.column('exp',width=50); self.tree.pack(fill='x'); self.tree.bind('<<TreeviewSelect>>',self.selected)
        self.vars={k:tk.StringVar() for k in ('angulo','x','vx','vy','w','exp','perfil')}
        for k,label in [('angulo','Angulo giro (°)'),('x','Longitud recta (mm)'),('vx','Vx (mm/s)'),('vy','Vy Teensy (mm/s)'),('w','Omega (rad/s)'),('exp','Exp desde aqui (vacio=heredar)'),('perfil','Perfil (vacio=heredar)')]:
            r=ttk.Frame(left); r.pack(fill='x',pady=1); ttk.Label(r,text=label).pack(side='left'); ttk.Entry(r,textvariable=self.vars[k],width=10).pack(side='right')
        ttk.Button(left,text='Aplicar cambios al nodo',command=self.apply).pack(fill='x',pady=3); ttk.Button(left,text='Guardar ruta JSON',command=self.save).pack(fill='x'); ttk.Button(left,text='Cargar ruta JSON',command=self.load).pack(fill='x'); self.fill()
        self.info=tk.StringVar(); ttk.Label(right,textvariable=self.info,justify='left').pack(anchor='w'); self.map=tk.Canvas(right,bg='#f4f5f6',highlightthickness=0); self.map.pack(fill='both',expand=True); self.overview=tk.Canvas(right,height=150,bg='#edf0f2',highlightthickness=0); self.overview.pack(fill='x')
        bar=ttk.Frame(vision); bar.pack(fill='x'); ttk.Button(bar,text='Abrir camara',command=self.open_camera).pack(side='left'); ttk.Button(bar,text='Ocultar vista',command=lambda:setattr(self,'preview',False)).pack(side='left'); ttk.Button(bar,text='Cerrar camara (detenido)',command=self.close_camera).pack(side='left'); self.scan=tk.BooleanVar(); ttk.Checkbutton(bar,text='Leer torreta',variable=self.scan,command=lambda:self.worker.cmd('scan',self.scan.get())).pack(side='left')
        expbar=ttk.Frame(vision); expbar.pack(fill='x',pady=4); self.exp=tk.StringVar(value='-8'); self.profile=tk.StringVar(value='original'); ttk.Label(expbar,text='Exposicion directa').pack(side='left'); ttk.Entry(expbar,textvariable=self.exp,width=6).pack(side='left'); ttk.Combobox(expbar,textvariable=self.profile,values=('original','fusion','tolerante','ipad'),state='readonly',width=11).pack(side='left'); ttk.Button(expbar,text='Aplicar ahora',command=self.exposure).pack(side='left'); self.minlat=tk.StringVar(value=str(C.LAT_MIN)); ttk.Label(expbar,text='Min Y conos mm/s').pack(side='left',padx=(8,2)); ttk.Entry(expbar,textvariable=self.minlat,width=5).pack(side='left'); ttk.Button(expbar,text='Fijar (detenido)',command=self.min_lateral).pack(side='left')
        vbody=ttk.Frame(vision); vbody.pack(fill='both',expand=True); self.camlabel=ttk.Label(vbody,text='Camara cerrada'); self.camlabel.pack(side='left',fill='both',expand=True); self.radar=tk.Canvas(vbody,width=350,height=350,bg='#f4f5f6',highlightthickness=0); self.radar.pack(side='right',fill='both',expand=True); self.vinfo=tk.StringVar(); ttk.Label(vision,textvariable=self.vinfo,wraplength=1000).pack(fill='x')
        ttk.Label(manual,text='Mantener pulsado para mover. Soltar, perder foco o ESC detiene.\nNo hay evasion automatica en manual; usar espacio despejado.').pack(anchor='w'); self.speed=tk.DoubleVar(value=50); ttk.Scale(manual,from_=20,to=100,variable=self.speed,orient='horizontal').pack(fill='x'); grid=ttk.Frame(manual); grid.pack(pady=20)
        for text,r,c,v in [('Adelante',0,1,(1,0,0)),('Izquierda',1,0,(0,1,0)),('Derecha',1,2,(0,-1,0)),('Atras',2,1,(-1,0,0)),('Giro izq',3,0,(0,0,1)),('Giro der',3,2,(0,0,-1))]:
            b=ttk.Button(grid,text=text); b.grid(row=r,column=c,padx=8,pady=8); b.bind('<ButtonPress-1>',lambda e,v=v:self.press(v)); b.bind('<ButtonRelease-1>',lambda e:self.release()); b.bind('<Leave>',lambda e:self.release())
        ttk.Button(grid,text='STOP',command=self.stop).grid(row=1,column=1); tabs.bind('<<NotebookTabChanged>>',lambda e:self.release()); self.tabs=tabs; self.visiontab=vision; root.after(100,self.tick)
    def busy(self): return self.worker.mode!='IDLE'
    def fill(self):
        self.tree.delete(*self.tree.get_children())
        for i,n in enumerate(self.route): self.tree.insert('', 'end',iid=str(i),text=n.nombre,values=(f'{math.degrees(n.theta):.1f}',n.exposicion if n.exposicion is not None else '—'))
    def selected(self,*_):
        s=self.tree.selection()
        if not s:return
        n=self.route[int(s[0])]
        for k,v in [('angulo',math.degrees(n.theta)),('x',n.x),('vx',n.vx),('vy',n.vy),('w',n.w),('exp',n.exposicion),('perfil',n.perfil)]:self.vars[k].set('' if v is None else str(v))
    def apply(self):
        if self.busy(): return messagebox.showwarning('Ruta','Detener antes de editar')
        try:
            i=int(self.tree.selection()[0]); n=self.route[i]; f=lambda k:float(self.vars[k].get()); a=math.radians(f('angulo')); x,vx,vy,w=map(f,('x','vx','vy','w')); exp=int(self.vars['exp'].get()) if self.vars['exp'].get() else None; p=self.vars['perfil'].get()
            if not all(math.isfinite(v) for v in (a,x,vx,vy,w)) or abs(a)>2*math.pi or x<0 or max(abs(vx),abs(vy))>250 or abs(w)>.6 or (a and (not w or a*w<0)) or (not a and w) or (exp is not None and not -13<=exp<=-1) or p not in ('','original','fusion','tolerante','ipad'): raise ValueError('Valores fuera de rango o signo de giro incompatible')
            n=replace(n,x=x,theta=a,vx=vx,vy=vy,w=w,exposicion=exp,perfil=p)
            if w: n.x,n.y,_=tramo(n,M.SIGNO_VY)[-1]
            self.route[i]=n; self.fill(); self.tree.selection_set(str(i))
        except Exception as e: messagebox.showerror('Nodo',str(e))
    def save(self):
        from dataclasses import asdict
        if self.busy():return
        Path('ruta_usuario.json').write_text(json.dumps([asdict(n) for n in self.route],indent=2),encoding='utf-8')
    def load(self):
        if self.busy():return
        try:
            ns=[M.Nodo(**d) for d in json.loads(Path('ruta_usuario.json').read_text(encoding='utf-8'))];
            if not ns or len({n.nombre for n in ns})!=len(ns) or [n.nombre for n in ns]!=[n.nombre for n in M.RUTA]: raise ValueError('Ruta incompatible')
            for n in ns:
                if not all(math.isfinite(v) for v in (n.x,n.y,n.theta,n.vx,n.vy,n.w)) or abs(n.w)>.6 or max(abs(n.vx),abs(n.vy))>250 or (n.theta and n.theta*n.w<=0) or (n.w and not n.theta): raise ValueError('Nodo invalido')
            self.route=ns; self.fill()
        except Exception as e:messagebox.showerror('Ruta',str(e))
    def start(self):
        if not self.busy() and self.startnode.get() in [n.nombre for n in self.route]: self.release(); self.worker.cmd('start',[replace(n) for n in self.route],self.startnode.get())
    def open_camera(self): self.preview=True; self.worker.cmd('camera')
    def close_camera(self): self.preview=False; self.worker.cmd('camera_off')
    def exposure(self):
        try:
            exp=int(self.exp.get()); assert -13<=exp<=-1; self.worker.cmd('exposure',exp,self.profile.get(),False)
        except Exception: messagebox.showerror('Exposicion','Usar entero entre -13 y -1')
    def min_lateral(self):
        try:
            value=float(self.minlat.get()); assert 50<=value<=100 and not self.busy(); self.worker.cmd("minlat",value)
        except Exception: messagebox.showerror("Min lateral","Detener y usar valor 50 a 100 mm/s")
    def press(self,v):
        if self.worker.mode in ('IDLE','MANUAL'): self.held=v; self.send_manual()
    def send_manual(self):
        if self.held:
            a,b,c=self.held; v=self.speed.get(); self.worker.cmd('manual',(a*v,b*v,c*.15),time.monotonic()+.28)
    def release(self):
        if self.held is not None: self.held=None; self.worker.cmd('release')
    def focus_out(self,e):
        self.root.after_idle(lambda:self.release() if self.root.focus_displayof() is None else None)
    def stop(self): self.held=None; self.worker.halt()
    def close(self): self.stop(); self.worker.quit.set(); self.root.after(100,self.wait_close)
    def wait_close(self):
        if self.worker.thread.is_alive(): self.root.after(100,self.wait_close)
        else:self.root.destroy()
    def tick(self):
        if self.worker.quit.is_set():return
        self.send_manual(); s=self.worker.snapshot;
        if s.get('mode')=='FAULT': self.held=None
        self.status.set(f"{s.get('mode','IDLE')} | {s.get('message','')}" + (' | SIM' if self.sim else ''))
        now=time.monotonic()
        if now-self.last_draw>.20:
            self.last_draw=now
            if self.tabs.index(self.tabs.select())==0: self.draw_map(s)
            elif self.tabs.index(self.tabs.select())==1: self.draw_radar(s)
            i=s.get('node')
            if i is not None and str(i) in self.tree.get_children():
                for iid in self.tree.get_children(): self.tree.item(iid,tags=('active',) if iid==str(i) else ())
                self.tree.tag_configure('active',background='#d6e8fa')
            c=self.worker.camera; r=c.ultimo if c else None
            if self.preview and c and c.raw and str(self.tabs.select())==str(self.visiontab):
                from PIL import Image,ImageTk
                import cv2
                raw=c.raw; source=r if r and r[1]==c.gen and r[0]>=raw[0]-4 else None; key=(source[0] if source else raw[0],bool(source))
                if key!=self.last_frame:
                    self.last_frame=key; frame=source[2] if source else raw[3]; view=cv2.resize(frame,(480,270),interpolation=cv2.INTER_AREA)
                    if source:
                        for d in source[3].get('conos',[]):
                            x,y,w,h=[int(d[k]*.375) for k in ('x','y','w','h')]; cv2.rectangle(view,(x,y),(x+w,y+h),(0,255,0),1)
                    cv2.line(view,(240,0),(240,270),(255,200,0),1); self.photo=ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(view,cv2.COLOR_BGR2RGB))); self.camlabel.configure(image=self.photo,text='')
            elif not self.preview:self.camlabel.configure(image='',text='Vista oculta')
            gate=s.get('gate') or {}; v=s.get('vision',{}); age=s.get('age'); self.vinfo.set(f"Conos={v.get('n_conos','-')} | centro Y={gate.get('y_cm',0):.1f} cm | proceso={v.get('procesamiento_ms',0):.1f} ms | edad={round(max(0,age),2) if age is not None else '-'} | exp leida={s.get('exposure')} | {getattr(c,'lat_status','')} | Y control={getattr(c,'lat_y',None)} | {s.get('camera_error') or ''}")
        self.root.after(100,self.tick)
    def draw_map(self,s):
        c=self.map; c.delete('all'); i=s.get('node'); i=i if i is not None and i<len(self.route) else next((i for i,n in enumerate(self.route) if n.nombre==self.startnode.get()),0); n=self.route[i]; pts=tramo(n,M.SIGNO_VY); x,y,th=s.get('pose',(0,0,0)); vx,vy,w=s.get('vel',(0,0,0)); self.info.set(f"{i+1}/{len(self.route)} {n.nombre} | {s.get('estado','-')} / {s.get('fase','-')}\nPose local estimada: X={x:.0f} Y={y:.0f} mm  θ={math.degrees(th):.1f}°\nVelocidad ordenada: {vx:.0f}, {vy:.0f} mm/s, {w:.2f} rad/s | ciclo {s.get('ms',0):.1f} ms")
        W,H=max(c.winfo_width(),100),max(c.winfo_height(),100); allp=[(a,b) for a,b,_ in pts]+[(x,y)]+list(s.get('trail',())); xmin=min(a for a,b in allp)-350;xmax=max(a for a,b in allp)+350;ymin=min(b for a,b in allp)-350;ymax=max(b for a,b in allp)+350;k=min((W-30)/(ymax-ymin),(H-30)/(xmax-xmin)); xy=lambda a,b:(W/2-(b-(ymin+ymax)/2)*k,H/2-(a-(xmin+xmax)/2)*k)
        def line(p,color,width=2):
            if len(p)>1:c.create_line(*[v for a,b in p for v in xy(a,b)],fill=color,width=width)
        line([(a,b) for a,b,_ in pts],'#3367a8',3); line(s.get('trail',()),'#13865c',2)
        for _,a,b in s.get('mem',()):u,v=xy(a,b);c.create_oval(u-2,v-2,u+2,v+2,fill='#bf3030',outline='')
        poly=[]
        for a,b in [(190,115),(190,-115),(-190,-115),(-190,115)]:poly+=xy(x+a*math.cos(th)-b*math.sin(th),y+a*math.sin(th)+b*math.cos(th))
        c.create_polygon(*poly,fill='#738799',outline='#253746'); c.create_line(*xy(x,y),*xy(x+240*math.cos(th),y+240*math.sin(th)),fill='#253746',arrow='last'); c.create_text(8,8,anchor='nw',text='Azul: nominal | Verde: odometria | Rojo: memoria local',fill='#253746')
        self.draw_overview(i,x,y)
    def draw_overview(self,i,x,y):
        c=self.overview;c.delete('all'); X=Y=th=0.; segments=[]; robot=(0,0)
        for j,n in enumerate(self.route):
            p=tramo(n,M.SIGNO_VY,24); co,si=math.cos(th),math.sin(th); points=[(X+co*a-si*b,Y+si*a+co*b) for a,b,_ in p]
            if j==i: robot=(X+co*x-si*y,Y+si*x+co*y)
            segments.append(points); X,Y=points[-1]; th+=n.theta
        allp=[p for seg in segments for p in seg]+[robot]; xmin=min(p[0] for p in allp); xmax=max(p[0] for p in allp); ymin=min(p[1] for p in allp); ymax=max(p[1] for p in allp); W=max(c.winfo_width(),100); H=max(c.winfo_height(),100); k=min((W-35)/max(ymax-ymin,1),(H-32)/max(xmax-xmin,1)); xy=lambda a,b:(W/2-(b-(ymin+ymax)/2)*k,H/2-(a-(xmin+xmax)/2)*k)
        for j,seg in enumerate(segments):
            c.create_line(*[v for a,b in seg for v in xy(a,b)],fill='#16865d' if j<i else '#2563a8' if j==i else '#aab1b8',width=3 if j==i else 2)
            u,v=xy(*seg[0]); c.create_text(u+5,v-3,text=str(j+1),font=('TkDefaultFont',8))
        u,v=xy(*robot); c.create_oval(u-4,v-4,u+4,v+4,fill='#222'); c.create_text(5,5,text='Ruta nominal global (no SLAM)',anchor='nw')
    def draw_radar(self,s):
        c=self.radar;c.delete('all'); W,H=max(c.winfo_width(),100),max(c.winfo_height(),100); u,v=W/2,H/2; k=min(W,H)/3200
        for d in (250,500,1000,1500):r=d*k;c.create_oval(u-r,v-r,u+r,v+r,outline='#c3c9cc');c.create_text(u+4,v-r,text=str(d),anchor='sw')
        c.create_line(u,0,u,H,fill='#999'); c.create_line(0,v,W,v,fill='#999'); c.create_rectangle(u-115*k,v-190*k,u+115*k,v+190*k,fill='#738799'); colors={'I':'#c47a00','T':'#2463aa','D':'#a43a91'}
        for _,d,a,name in s.get('points',()):x=u+d*k*math.sin(math.radians(a));y=v-d*k*math.cos(math.radians(a));c.create_oval(x-2,y-2,x+2,y+2,fill=colors[name],outline='')
        c.create_text(5,5,anchor='nw',text=f"Torreta: I / ToF / D / servo\n{ s.get('raw') }\nUltimo barrido relativo (sin compensar movimiento)")

def launch(sim=False):
    root=tk.Tk(); ui=UI(root,sim)
    import signal
    for name in ('SIGTERM','SIGHUP'):
        if hasattr(signal,name): signal.signal(getattr(signal,name),lambda *_:root.after(0,ui.close))
    root.mainloop()
