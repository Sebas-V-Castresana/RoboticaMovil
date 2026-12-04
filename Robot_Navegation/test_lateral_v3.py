"""Software tests for actual maestro + virtual bus; no physical hardware."""
import time, unittest
from unittest.mock import patch
import numpy as np
import main as M
import conos as C
from control_robusto import LateralPulse
from test_continuidad import Clock, RecordingBus
M.configurar(); V=M.V
STOP=(0,0,0)
class TestLateral(unittest.TestCase):
    def setUp(self):
        self.clock=Clock(); p=patch.object(time,'monotonic',self.clock.monotonic);p.start();self.addCleanup(p.stop)
        p=patch.object(time,'sleep',lambda _:None);p.start();self.addCleanup(p.stop)
        self.b=RecordingBus();self.m=M.Maestro(self.b,'recta3m');self.addCleanup(self.m.restaurar)
        c=C.NavegadorConos.__new__(C.NavegadorConos);c.gen=0;c.visto=-1;c.ultimo=None;c.raw=None;c.error=None;c.analizar=True;c.maniobra=V.Maniobra();c.inf=np.array([0,85,80],np.uint8);c.sup=np.array([22,255,255],np.uint8);c.settings=(-8,'original',False);c.iniciar();self.c=c;self.m.conos=c;self.m.iniciar_nodo();self.m.tomar_vision('test');self.im=np.zeros((720,1280,3),np.uint8);self.n=0
    def fresh(self,y=None,d=130):
        self.n+=1;t=self.clock.t;gate=None if y is None else dict(x_cm=d,y_cm=y,yaw_deg=0);self.c.ultimo=(self.n,self.c.gen,self.im,{'n_conos':2 if gate else 0,'conos':[]},gate,t);self.c.raw=(self.n,self.c.gen,t,self.im)
    def tick(self,t=.1):self.clock.t+=t;self.m.ciclo()
    def test_contiguous_lateral_and_actual_settle(self):
        self.fresh(12);self.m.ciclo();self.assertEqual(self.b.cmd,(0,80,0));end=self.c.until
        while self.clock.t+.1<end:
            self.tick();self.assertEqual(self.b.cmd,(0,80,0))
        self.tick(.2);self.assertEqual(self.b.cmd,STOP);self.assertGreaterEqual(self.c.next_frame_after,self.clock.t+.24)
        self.fresh(5);self.tick(.1);self.assertEqual(self.b.cmd,STOP)
        self.clock.t=self.c.next_frame_after+.01;self.fresh(5);self.m.ciclo();self.assertEqual(self.b.cmd,(0,80,0));self.assertGreaterEqual(self.c.lat_duration,.35)
    def test_negative(self):
        self.fresh(-10);self.m.ciclo();self.assertEqual(self.b.cmd,(0,-80,0))
    def test_orange_near(self):
        self.fresh(None);self.c.maniobra.modo='NARANJA'
        with patch.object(V,'centro_naranjas',return_value=(58,-7)):
            self.m.ciclo()
        self.assertEqual(self.b.cmd,(0,-80,0));self.assertIsNone(self.c.blind_until)
    def test_centered_cross_preserved(self):
        self.fresh(1,60);self.m.ciclo();self.assertEqual(self.b.cmd,(80,0,0));self.assertIsNotNone(self.c.blind_until)
    def test_no_repeat_without_frame(self):
        self.fresh(8);self.m.ciclo();self.tick(.8);self.assertEqual(self.b.cmd,STOP);self.tick(.3);self.assertEqual(self.b.cmd,STOP)
    def test_camera_exception(self):
        self.fresh(8);self.m.ciclo();self.c.error='camera error';self.clock.t+=.1
        with self.assertRaises(M.Fallo):self.m.ciclo()
        self.m.detener_seguro();self.assertEqual(self.b.cmd,STOP)
    def test_nack_lateral(self):
        self.fresh(8)
        with patch.object(self.m,'_enviar_original',return_value=False):
            with self.assertRaisesRegex(M.Fallo,'NACK'):self.m.ciclo()
        self.m.detener_seguro();self.assertEqual(self.b.cmd,STOP)
    def test_worker_stop(self):
        from interfaz import Worker
        self.fresh(8);self.m.ciclo();w=Worker.__new__(Worker);w.m=self.m;w.bus=self.b;w.mode='AUTO';w.message='test';w.zero();self.assertEqual(self.b.cmd,STOP);self.assertEqual(w.mode,'IDLE')
    def test_minimum_escalation(self):
        p=LateralPulse();v=[p.plan(10)[0] for _ in range(6)];self.assertEqual(v,[80,80,90,90,100,100]);self.assertRaises(RuntimeError,p.plan,10)
    def test_wrong_sign(self):
        p=LateralPulse();p.plan(10);p.plan(13);self.assertRaisesRegex(RuntimeError,'diverge',p.plan,16)
    def test_near_limit(self):
        p=LateralPulse();v,t=p.plan(3.01);self.assertEqual(v,80);self.assertEqual(t,.35);self.assertEqual(p.plan(3.),(0.,0.))
if __name__=='__main__':unittest.main(verbosity=2)
