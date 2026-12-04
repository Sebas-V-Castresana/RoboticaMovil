"""Compare real Python pulse controllers with a hypothetical lateral plant.
No identified parameters, motor/encoder telemetry or physical validation.
Run with --baseline path/to/old/conos.py to compare exact previous controller.
"""
import argparse, contextlib, csv, importlib.util, io, math, random, statistics
from collections import deque
from unittest.mock import patch
import numpy as np
import main as M
import conos as C
M.configurar(); V=M.V
class Clock:
    t=100.
    def monotonic(self): return self.t

def run(module, initial, seed, dead, startup, tau, gain, delay, noise, drop, loss=False, jam=False):
    clock=Clock(); rng=random.Random(seed)
    c=module.NavegadorConos.__new__(module.NavegadorConos); c.gen=0;c.visto=-1;c.ultimo=None;c.maniobra=V.Maniobra();c.inf=np.array([0,85,80],np.uint8);c.sup=np.array([22,255,255],np.uint8)
    frame=np.zeros((720,1280,3),np.uint8); q=deque(); history=deque(maxlen=3)
    cmd=0.; velocity=0.; error=initial; start_run=0.; n=0; reverse=0; prevsign=0; fault=''; max_overshoot=0.; afterloss=None; loss_dist=0.; errors=[]; maxcmd=0
    def send(bus,x,y,w):
        nonlocal cmd
        cmd=int(y);return True
    with patch.object(module.time,'monotonic',clock.monotonic),patch.object(V,'send_velocity',send),contextlib.redirect_stdout(io.StringIO()):
        c.iniciar()
        for i in range(3000):
            t=i*.02;clock.t=100+t
            if abs(cmd)>=dead and not jam:
                start_run+=.02
            else: start_run=0.
            target=gain*cmd if start_run>=startup and abs(cmd)>=dead and not jam else 0.
            velocity+=(target-velocity)*(1-math.exp(-.02/tau)); error-=velocity*.02/10
            if loss and t>=2:
                if afterloss is None: afterloss=error
                loss_dist=max(loss_dist,abs(error-afterloss))
            if i%8==0 and not(loss and t>=2) and rng.random()>=drop:
                n+=1; history.append(error+rng.gauss(0,noise)); q.append((t+delay,n,clock.t,statistics.median(history)))
            while q and q[0][0]<=t:
                _,nn,ts,y=q.popleft();c.ultimo=(nn,0,frame,{'n_conos':2,'conos':[]},{'x_cm':130.,'y_cm':y,'yaw_deg':0.},ts)
            if i%5==0 and not fault:
                try:c.paso(None)
                except RuntimeError as e: fault=str(e);cmd=0.
                maxcmd=max(maxcmd,abs(cmd));sign=(cmd>0)-(cmd<0)
                if sign and prevsign and sign!=prevsign:reverse+=1
                if sign:prevsign=sign
            max_overshoot=max(max_overshoot,max(0.,-math.copysign(1.,initial)*error));errors.append(error)
    success=max(map(abs,errors[-100:]))<=3.5 and not fault
    settled=next((i*.02 for i in range(len(errors)) if i>0 and all(abs(e)<=3.5 for e in errors[i:])),None) if success else None
    return dict(final_cm=round(error,3),success=success,settle_s=round(settled,2) if settled is not None else '',overshoot_cm=round(max_overshoot,3),reversals=reverse,loss_travel_cm=round(loss_dist,3),max_cmd=maxcmd,fault=fault)

def main():
    p=argparse.ArgumentParser();p.add_argument('--baseline');a=p.parse_args();modules={'V3':C}
    if a.baseline:
        spec=importlib.util.spec_from_file_location('old_conos',a.baseline); old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old);modules={'anterior':old,**modules}
    scenarios=[('normal',20,.08,.12,1.,.08,.25,0.),('arranque lento',45,.25,.15,.9,.12,.35,.05),('zona muerta 60',60,.15,.18,.8,.15,.35,.05),('zona muerta 85',85,.22,.20,.9,.20,.35,.08),('inercia y ganancia',25,.08,.30,1.5,.15,.45,.05),('vision lenta',45,.20,.20,.9,.44,.5,.12),('deslizamiento',50,.18,.22,.55,.18,.5,.10)]
    rows=[]
    # Previous GUI set to 45, its max remains 50; new pulse uses its own default.
    V.V_LAT_MIN=45
    for name,*args in scenarios:
        for version,module in modules.items():
            for initial in (-25,-8,-4,4,8,25):
                for seed in range(3):rows.append(dict(scenario=name,version=version,initial_cm=initial,seed=seed,**run(module,initial,seed,*args)))
    for version,module in modules.items():
        for name,loss,jam in [('perdida imagen',True,False),('motor inmovil',False,True)]:
            rows.append(dict(scenario=name,version=version,initial_cm=25,seed=0,**run(module,25,0,45,.18,.18,.9,.15,.3,0.,loss=loss,jam=jam)))
    with open('simulacion_lateral_V3.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for name,*_ in scenarios:
        for version in modules:
            r=[x for x in rows if x['scenario']==name and x['version']==version];ok=[x for x in r if x['success']];print(name,version,'centrados',len(ok),'/',len(r),'fallos',sum(bool(x['fault']) for x in r),'sobrepaso max',round(max(x['overshoot_cm'] for x in r),2),'tiempo medio',round(statistics.mean(x['settle_s'] for x in ok),2) if ok else '-')
    for version in modules:
        r=[x for x in rows if x['version']==version and x['scenario'] not in ('perdida imagen','motor inmovil')];print('TOTAL',version,sum(x['success'] for x in r),'/',len(r))
    for r in rows[-2*len(modules):]:print(r)
if __name__=='__main__':main()
