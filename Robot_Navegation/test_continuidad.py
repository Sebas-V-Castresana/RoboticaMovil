"""Regression of close-pair disappearance, through maestro and virtual I2C."""
import unittest, math, time
from unittest.mock import patch
import cv2, numpy as np
import main as M
import conos as C
from simulador import BusSim
M.configurar(); V=M.V
STOP=(0.,0.,0.)
class Clock:
    t=100.
    def monotonic(self):return self.t
class RecordingBus(BusSim):
    def __init__(self):super().__init__();self.writes=[]
    def i2c_rdwr(self,msg):
        super().i2c_rdwr(msg)
        if msg.addr==0x65 and not msg.flags&1:self.writes.append(self.cmd)
class Tests(unittest.TestCase):
    def setUp(self):
        q=patch.object(V,"DISPARO_ANTICIPADO_CM",65.);q.start();self.addCleanup(q.stop)
        self.clock=Clock();self.p=patch.object(time,'monotonic',self.clock.monotonic);self.p.start();self.addCleanup(self.p.stop)
        self.sleep=patch.object(time,'sleep',lambda _:None);self.sleep.start();self.addCleanup(self.sleep.stop)
        self.inf=np.array([0,85,80],np.uint8);self.sup=np.array([22,255,255],np.uint8)
        self.img=np.zeros((720,1280,3),np.uint8)
    def pair(self):
        im=self.img.copy();col=tuple(map(int,cv2.cvtColor(np.uint8([[[177,235,65]]]),cv2.COLOR_HSV2BGR)[0,0]))
        for x in (30,1250):cv2.rectangle(im,(x-20,220),(x+20,650),col,-1)
        return im
    def manstep(self,man,im=None,gate=None):
        return man.paso(self.img if im is None else im,self.inf,self.sup,[],gate,(60.,0.,0.) if gate else STOP,captura=self.clock.t)
    def test_geometric_close_immediate(self):
        m=V.Maniobra();self.assertTrue(self.manstep(m,gate=dict(x_cm=60,y_cm=1))[1]);self.assertEqual(m.modo,'CIEGO')
    def test_fresh_loss_even_without_orange(self):
        m=V.Maniobra();self.assertFalse(self.manstep(m,gate=dict(x_cm=72,y_cm=1))[1]);self.clock.t+=.2;self.assertTrue(self.manstep(m)[1])
    def test_one_orange_after_valid_pair(self):
        m=V.Maniobra();self.manstep(m,gate=dict(x_cm=73,y_cm=0));im=self.pair();im[:,640:]=0;self.clock.t+=.2;self.assertTrue(self.manstep(m,im)[1])
    def test_two_orange_with_prior(self):
        m=V.Maniobra();self.manstep(m,gate=dict(x_cm=74,y_cm=1));self.clock.t+=.2;self.assertTrue(self.manstep(m,self.pair())[1])
    def test_invalid_history(self):
        for d,y,age in [(100,0,.2),(70,8,.2),(70,0,1.6)]:
            m=V.Maniobra();m.recordar_puerta(dict(x_cm=d,y_cm=y),self.clock.t-age);self.assertFalse(self.manstep(m)[1])
    def test_no_reference_no_blind(self):
        m=V.Maniobra();im=self.pair();im[:,640:]=0;self.assertFalse(self.manstep(m,im)[1])
    def test_reset(self):
        m=V.Maniobra();m.recordar_puerta(dict(x_cm=70,y_cm=0));m.reiniciar();self.assertFalse(self.manstep(m)[1])
    def setup_maestro(self):
        b=RecordingBus();m=M.Maestro(b,'recta3m');self.addCleanup(m.restaurar)
        c=C.NavegadorConos.__new__(C.NavegadorConos);c.gen=0;c.visto=-1;c.ultimo=None;c.raw=None;c.error=None;c.analizar=True;c.maniobra=V.Maniobra();c.inf=self.inf;c.sup=self.sup;c.settings=(-8,'original',False);c.iniciar();m.conos=c;m.iniciar_nodo();return m,c,b
    def fresh(self,c,n,gate=None,im=None):
        frame=self.img if im is None else im;c.ultimo=(n,c.gen,frame,{'n_conos':2 if gate else 0,'conos':[]},gate,self.clock.t);c.raw=(n,c.gen,self.clock.t,frame)
    def test_full_bus_cross_after_loss(self):
        m,c,b=self.setup_maestro();i=m.i;gate=dict(x_cm=72,y_cm=0,yaw_deg=0)
        self.fresh(c,1,gate);m.tomar_vision('test takeover');m.ciclo();self.clock.t+=.3
        self.fresh(c,2);b.writes.clear();m.ciclo();self.assertEqual(b.cmd,(80,0,0));self.assertIsNotNone(c.blind_until);self.assertEqual(b.writes,[(80,0,0)])
        # Camera ceases entirely AFTER commitment. Every write stays forward.
        c.error='simulated capture failure';c.ultimo=None;c.raw=None
        end=c.blind_until
        while self.clock.t+.1<end:
            self.clock.t+=.1;m.ciclo();self.assertEqual(b.cmd,(80,0,0))
        self.assertTrue(all(v==(80,0,0) for v in b.writes));self.clock.t=end;m.ciclo();self.assertEqual(b.cmd,STOP);self.assertEqual(m.i,i+1);self.assertEqual((m.pose.x,m.pose.y,m.pose.θ),(0.,0.,0.));self.assertIsNone(c.blind_until)
        print('I2C simulation: %d forward commands then stop; next node %s'%(sum(v==(80,0,0) for v in b.writes),m.nodo.nombre))
    def test_stale_wait_not_repeatedly_deferred(self):
        m,c,b=self.setup_maestro();m.tomar_vision('test');c.vel=(0.,30.,0.);c.until=self.clock.t+1;c.raw=(1,c.gen,self.clock.t,self.img);m.ciclo();deadline=c.next_frame_after
        self.clock.t+=.1;c.raw=(2,c.gen,self.clock.t,self.img);m.ciclo();self.assertEqual(c.next_frame_after,deadline)
        self.clock.t+=.1;self.fresh(c,3,dict(x_cm=60,y_cm=0,yaw_deg=0));m.ciclo();self.assertEqual(b.cmd,(80,0,0))
    def test_capture_loss_before_commit(self):
        m,c,b=self.setup_maestro();m.tomar_vision('test');self.clock.t+=3
        with self.assertRaisesRegex(M.Fallo,'captura USB'):m.ciclo()
        self.assertEqual(b.cmd,STOP)
    def test_nack_during_blind(self):
        m,c,b=self.setup_maestro();m.tomar_vision('test');self.fresh(c,1,dict(x_cm=60,y_cm=0,yaw_deg=0));m.ciclo();self.clock.t+=.1
        with patch.object(m,'_enviar_original',return_value=False):
            with self.assertRaisesRegex(M.Fallo,'NACK'):m.ciclo()
        m.detener_seguro();self.assertEqual(b.cmd,STOP)
    def test_worker_stop_during_cross(self):
        from interfaz import Worker
        m,c,b=self.setup_maestro();m.tomar_vision('test');self.fresh(c,1,dict(x_cm=60,y_cm=0,yaw_deg=0));m.ciclo();self.assertEqual(b.cmd,(80,0,0))
        w=Worker.__new__(Worker);w.m=m;w.bus=b;w.mode='AUTO';w.message='test';w.zero();self.assertIsNone(w.m);self.assertEqual(w.mode,'IDLE');self.assertEqual(b.cmd,STOP)
    def test_exposure_change_clears_memory(self):
        m,c,b=self.setup_maestro();self.fresh(c,1,dict(x_cm=73,y_cm=0,yaw_deg=0));m.tomar_vision('test');c.set_exposure(-6);self.fresh(c,2);m.ciclo();self.assertIsNone(c.blind_until);self.assertEqual(b.cmd,STOP)
if __name__=='__main__':unittest.main(verbosity=2)
