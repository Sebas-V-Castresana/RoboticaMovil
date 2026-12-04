"""Reproducible software tests (no physical robot). python3 test_gui_robot.py"""
import math, unittest, time, statistics, random, sys
from unittest.mock import patch
import numpy as np
import cv2
import main as M
import conos as C
from control_robusto import twist_step, tramo
from simulador import BusSim, CameraSim
M.configurar()
V=M.V

class Clock:
    t=0.
    def monotonic(self):return self.t

class FakeCamera:
    def __init__(self):self.gen=0;self.ultimo=None;self.error=None;self.aruco=False;self.analizar=True
    def set_exposure(self,*a):self.gen+=1
    def reiniciar(self):self.gen+=1
    def iniciar(self):pass

class Tests(unittest.TestCase):
    def test_twist(self):
        x,y,t=twist_step(0,0,0,100,0,-.2,math.pi/.4)
        self.assertAlmostEqual(x,500);self.assertAlmostEqual(y,-500);self.assertAlmostEqual(t,-math.pi/2)
    def test_route(self):
        for n in M.RUTA:
            self.assertAlmostEqual(tramo(n)[-1][2],n.theta)
    def test_bus(self):
        b=BusSim();self.assertTrue(M.E.send_velocity(b,50,-25,.12)); self.assertEqual(b.cmd,(50,-25,.12));self.assertEqual(len(M.E.read_turret(b)),4)
    def test_local_reset(self):
        b=BusSim();m=M.Maestro(b,'giroDer90');m.conos=FakeCamera();m.iniciar_nodo();m.pose.x=400;m.pose.y=90;m.pose.θ=.8;m.pose.vx=100;m.avanzar('test');self.assertEqual((m.pose.x,m.pose.y,m.pose.θ,m.pose.vx),(0,0,0,0));self.assertEqual(m.nodo.nombre,'recta4m');m.restaurar()
    def test_turret_timeout(self):
        b=BusSim();m=M.Maestro(b,'recta3m');m.conos=FakeCamera();m.iniciar_nodo();m.t_torreta=time.monotonic()-3;m.paquete_anterior=(1,2,3,90)
        with patch.object(M.E,'read_turret',return_value=m.paquete_anterior):
            with self.assertRaises(M.Fallo):m.leer_torreta()
        m.restaurar()
    def test_invalid_turret(self):
        b=BusSim();m=M.Maestro(b,'recta3m');m.conos=FakeCamera();m.iniciar_nodo()
        with patch.object(M.E,'read_turret',return_value=(1,2,3,200)):self.assertIsNone(m.leer_torreta())
        m.restaurar()
    def test_stale_visual(self):
        c=C.NavegadorConos.__new__(C.NavegadorConos);c.gen=3;c.visto=-1;c.ultimo=(1,3,None,{},None,time.monotonic()-1);self.assertIsNone(c._nuevo())
    def test_wrong_generation(self):
        c=C.NavegadorConos.__new__(C.NavegadorConos);c.gen=3;c.visto=-1;c.ultimo=(1,2,None,{},None,time.monotonic());self.assertIsNone(c._nuevo())
    def test_blind_nonblocking(self):
        c=C.NavegadorConos.__new__(C.NavegadorConos);c.blind_until=time.monotonic()+10
        with patch.object(V,'send_velocity',return_value=True) as send:
            t=time.monotonic();self.assertFalse(c.paso(None));self.assertLess(time.monotonic()-t,.1);send.assert_called_with(None,V.V_CIEGO,0,0)
            c.blind_until=0;self.assertTrue(c.paso(None));send.assert_called_with(None,0,0,0)
    def test_vision_sign(self):
        for y in (-20,20):
            vx,vy,w=V.calcular_velocidad(dict(x_cm=100,y_cm=y,yaw_deg=0));self.assertGreater(vy*y,0) # Teensy + right; odom sign -1
    def test_no_blind_on_loss(self):
        man=V.Maniobra();man.modo='NARANJA';man.ultima_d=50;man.ultima_y=20
        with patch.object(V,'centro_naranjas',return_value=None):
            for _ in range(8):self.assertEqual(man.paso(np.zeros((1,1,3)),None,None,[],None,(0,0,0)),((0.,0.,0.),False))
    def test_blind_only_centered(self):
        man=V.Maniobra();man.modo='NARANJA';man.ultima_d=60
        with patch.object(V,'centro_naranjas',return_value=(50,15)):
            vel,blind=man.paso(np.zeros((1,1,3)),None,None,[],None,(0,0,0));self.assertFalse(blind);self.assertNotEqual(vel[1],0)
        with patch.object(V,'centro_naranjas',return_value=(50,1)):
            self.assertFalse(man.paso(np.zeros((1,1,3)),None,None,[],None,(0,0,0))[1])
            self.assertTrue(man.paso(np.zeros((1,1,3)),None,None,[],None,(0,0,0))[1])
    def test_camera_pipeline(self):
        c=C.NavegadorConos(CameraSim)
        try:
            end=time.monotonic()+3
            while time.monotonic()<end and (not c.ultimo or not c.ultimo[4]):time.sleep(.05)
            self.assertIsNone(c.error);self.assertIsNotNone(c.ultimo);self.assertEqual(c.ultimo[3]['n_conos'],2);self.assertIsNotNone(c.ultimo[4]);self.assertLess(time.monotonic()-c.ultimo[5],.55)
            c.set_exposure(-7,'original');self.assertIsNone(c._nuevo())
        finally:c.cerrar()
    def test_manual_deadman(self):
        from interfaz import Worker
        w=Worker(True)
        try:
            w.cmd('manual',(50,0,0),time.monotonic()+.35);time.sleep(.2);self.assertEqual(w.bus.cmd,(50,0,0));time.sleep(.4);self.assertEqual(w.bus.cmd,(0,0,0))
            w.cmd('manual',(50,0,0),time.monotonic()+1);time.sleep(.2);w.halt();time.sleep(.25);self.assertEqual(w.bus.cmd,(0,0,0))
        finally:w.quit.set();w.thread.join(2)
    def test_manual_queue_expired(self):
        from interfaz import Worker
        w=Worker(True)
        try:
            w.cmd('manual',(50,0,0),time.monotonic()-1);time.sleep(.2);self.assertIsNone(w.bus)
        finally:w.quit.set();w.thread.join(2)
    def test_turn_execution(self):
        from interfaz import Worker
        from dataclasses import replace
        # use a small test turn, followed by zero-motion terminal node
        r=[replace(M.RUTA[1],theta=-.18),M.Nodo('test_fin',0,0,0,0,0,0)]
        w=Worker(True); original=M.RUTA; initial=M.NODO_INICIAL
        try:
            M.NODO_INICIAL=r[0].nombre;w.cmd('start',r,r[0].nombre)
            end=time.monotonic()+8
            while time.monotonic()<end and w.message!='Mision finalizada':time.sleep(.08)
            self.assertEqual(w.message,'Mision finalizada');self.assertEqual(w.bus.cmd,(0,0,0));self.assertAlmostEqual(w.bus.pose[2],-.18,delta=.055)
        finally:w.quit.set();w.thread.join(2);M.RUTA=original;M.NODO_INICIAL=initial

if __name__=='__main__':unittest.main(verbosity=2)
