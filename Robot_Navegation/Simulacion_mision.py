"""Simulación acelerada de navegación real del maestro con sensores ideales.
No representa dinámica, ruido, paredes ni física mecanum real.
"""
import math, csv, time
from unittest.mock import patch
from dataclasses import replace
import main as M
from simulador import BusSim
from test_gui_robot import FakeCamera, Clock

M.configurar()

def escenario(obstacle=True):
    clock=Clock(); clock.t=100.; original=M.RUTA; M.RUTA=[M.Nodo(M.NODO_INICIAL,1500,0,0,70,0,0),M.Nodo('fin_sim',0,0,0,0,0,0)]
    with patch.object(time,'monotonic',clock.monotonic),patch.object(time,'sleep',lambda s:None):
        b=BusSim()
        if not obstacle:
            def read(_):
                a=45+int((clock.t*15)%31)*3; return (200,999,200,a)
        else:read=M.E.read_turret
        m=M.Maestro(b);m.conos=FakeCamera();m.iniciar_nodo();trace=[];result='TIMEOUT'; clearance=1e6
        try:
            with patch.object(M.E,'read_turret',read):
                for i in range(1800):
                    clock.t+=.1;m.ciclo();x,y,t=b.pose;co,si=math.cos(t),math.sin(t);dx=700-x;dy=-y;rx=co*dx+si*dy;ry=-si*dx+co*dy
                    if obstacle:clearance=min(clearance, math.hypot(max(abs(rx)-190,0),max(abs(ry)-115,0))-90)
                    trace.append((clock.t-100,x,y,t,m.i,getattr(m,'fase','-'),*b.cmd))
                    if m.terminado:result='FIN';break
        except Exception as e:result='FALLO: '+str(e)
        finally:m.detener_seguro();m.restaurar();M.RUTA=original
    return result,clearance,trace

if __name__=='__main__':
    for obs in [False,True]:
        result,cl,trace=escenario(obs); name='obstaculo' if obs else 'libre';print(name,result,'tiempo',round(trace[-1][0],1),'clearance mm',round(cl,1) if obs else 'N/A','ultimo',trace[-1])
        with open('mision_'+name+'.csv','w',newline='') as f:
            w=csv.writer(f);w.writerow(['t','x','y','theta','node','phase','vx','vy_teensy','w']);w.writerows(trace)
