"""Comparacion reproducible del lazo lateral V original vs nuevo, NO modelo mecanico identificado.
No prueba colisiones, trayecto completo ni rendimiento de una Pi real.
"""
import csv, math, random, statistics, time
from unittest.mock import patch
from collections import deque
import numpy as np
import cv2
import main as M
import conos as C
from simulador import CameraSim
M.configurar(); V=M.V

class Clock:
    t=0.
    def monotonic(self):return self.t

def run(initial,delay,tau,gain,noise,drop,dead,seed,old=False,loss=False):
    rng=random.Random(seed); clock=Clock(); c=C.NavegadorConos.__new__(C.NavegadorConos); c.maniobra=V.Maniobra();c.gen=0;c.visto=-1;c.ultimo=None
    c.inf=np.array([0,85,80],np.uint8);c.sup=np.array([22,255,255],np.uint8);frame=np.zeros((720,1280,3),np.uint8)
    error=initial; vel=0.; cmd=0.; q=deque();hist=deque(maxlen=3 if not old else 5); num=0; last_result=-100; opposite=0.; total=0.; settle=None; signchanges=0; prevsign=0; losttravel=0.; loss_start=None; all_errors=[]; command_after_loss=[]
    def send(bus,x,y,w):
        nonlocal cmd
        cmd=int(y);return True
    with patch.object(C.time,'monotonic',clock.monotonic),patch.object(V,'send_velocity',send):
        c.iniciar()
        for i in range(4500):
            t=i*.02;clock.t=t
            target=gain*cmd if abs(cmd)>=dead else 0.
            vel+=(target-vel)*(1-math.exp(-.02/tau)); error-=vel*.02/10;total+=abs(vel)*.02/10
            if loss and t>=2:
                if loss_start is None: loss_start=error
                losttravel=max(losttravel,abs(error-loss_start))
            if i%max(1,round((.14 if delay<.3 else .22)/.02))==0 and not(loss and t>=2) and rng.random()>=drop:
                hist.append(error+rng.gauss(0,noise)); y=statistics.median(hist);num+=1;q.append((t+delay,num,t,y))
            while q and q[0][0]<=t:
                _,n,capture,y=q.popleft(); f={'x_cm':130.,'y_cm':y,'yaw_deg':0.};c.ultimo=(n,0,frame,{'conos':[],'n_conos':2},f,capture)
            if i%5==0:
                if old:
                    if c.ultimo and c.ultimo[0]!=c.visto:
                        c.visto=c.ultimo[0];last_result=t; e=c.ultimo[4]['y_cm'];cmd=0 if abs(e)<5 else math.copysign(max(25,min(100,.2*abs(e))),e)
                    elif t-last_result>2:cmd=0.
                else:c.paso(None)
                s=1 if cmd>0 else -1 if cmd<0 else 0
                if s and prevsign and s!=prevsign:signchanges+=1
                if s:prevsign=s
                if loss and t>=3:command_after_loss.append(abs(cmd))
            opposite=max(opposite, max(0,-math.copysign(1,initial)*error));all_errors.append(error)
    # settled: final 2s within 3.5 cm, report first point after which all samples remain <=3.5
    if max(map(abs,all_errors[-100:]))<=3.5:
        outside=[i for i,e in enumerate(all_errors) if abs(e)>3.5];settle=(outside[-1]+1)*.02 if outside else 0
    return dict(final_cm=round(error,3),overshoot_cm=round(opposite,3),settle_s=round(settle,2) if settle is not None else '',reverse_count=signchanges,travel_cm=round(total,3),loss_travel_cm=round(losttravel,3),after_loss_max_cmd=max(command_after_loss,default=0))

def main():
    scenarios=[('nominal',.08,.12,1.,.2,0.,20),('latencia',.28,.20,1.15,.5,.1,20),('deslizamiento',.14,.30,.65,.5,.12,20),('ganancia alta',.18,.30,1.5,.5,.08,20),('zona muerta 28',.10,.18,.9,.4,.05,28),('vision lenta',.48,.25,1.,.6,.18,20)]
    rows=[]
    for name,delay,tau,gain,noise,drop,dead in scenarios:
        for initial in (-25,-8,8,25):
            for seed in range(3):
                for old in (True,False):
                    rows.append(dict(scenario=name,initial_cm=initial,seed=seed,version='original' if old else 'nueva',**run(initial,delay,tau,gain,noise,drop,dead,seed,old)))
    for old in (True,False):
        rows.append(dict(scenario='perdida total',initial_cm=25,seed=0,version='original' if old else 'nueva',**run(25,.15,.20,1.,.3,0,20,0,old,True)))
    with open('simulacion_lateral.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for name,*_ in scenarios:
        for ver in ('original','nueva'):
            r=[r for r in rows if r['scenario']==name and r['version']==ver]; ok=[x for x in r if x['settle_s']!=''];print(name,ver,'centrados',len(ok),'/',len(r),'error final max',round(max(abs(x['final_cm']) for x in r),2),'overshoot max',round(max(x['overshoot_cm'] for x in r),2),'tiempo medio',round(statistics.mean(x['settle_s'] for x in ok),2) if ok else '-')
    print('Perdida total: ',[r for r in rows if r['scenario']=='perdida total'])
    # CPU benchmark on actual native synthetic frame, not Pi. Report wall time only.
    cv2.setNumThreads(1);cam=CameraSim();_,f=cam.read();f=cv2.rotate(f,cv2.ROTATE_180);inf=np.array([0,85,80],np.uint8);sup=np.array([22,255,255],np.uint8)
    rng=np.random.default_rng(1); noisy=np.clip(f.astype(np.int16)+rng.normal(0,10,f.shape),0,255).astype(np.uint8)
    for name,im in [('dos conos',f),('ruido sintetico',noisy),('fondo vacio',np.zeros_like(f))]:
        for profile in ('original','fusion','tolerante'):
            ts=[];counts=[]
            for i in range(21):
                t=time.perf_counter();_,_,d=V.procesar_frame(im,None,None,None,inf,sup,False,None,False,profile=='tolerante',True,None,fusion=profile=='fusion',analizar_aruco=False,dibujar=False);elapsed=(time.perf_counter()-t)*1000
                if i:ts.append(elapsed);counts.append(d['n_conos'])
            print('CPU local',name,profile,'mediana ms',round(statistics.median(ts),2),'p95 ms',round(float(np.percentile(ts,95)),2),'detecciones',sorted(set(counts)))
if __name__=='__main__':main()
