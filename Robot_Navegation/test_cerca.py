import unittest,time
from unittest.mock import patch
import cv2,numpy as np
import main as M
from simulador import BusSim
M.configurar();V=M.V
STOP=(0.,0.,0.)
class TestCerca(unittest.TestCase):
    def setUp(self):
        self.inf=np.array([0,85,80],np.uint8);self.sup=np.array([22,255,255],np.uint8)
        self.img=np.zeros((720,1280,3),np.uint8);self.m=V.Maniobra()
    def pair(self,shift=0):
        im=self.img.copy(); col=tuple(int(i) for i in cv2.cvtColor(np.uint8([[[177,235,65]]]),cv2.COLOR_HSV2BGR)[0,0]);
        for x in (30+shift,1250+shift):
            cv2.rectangle(im,(x-20,220),(x+20,650),col,-1)
        return im
    def step(self,im):return self.m.paso(im,self.inf,self.sup,[],None,STOP)
    def test_red_dark_pair_no_history(self):
        im=self.pair(); self.assertIsNotNone(V.centro_naranjas(im,self.inf,self.sup));self.assertEqual(self.step(im),(STOP,False));self.assertEqual(self.step(im),(STOP,True))
    def test_black_no_cross(self):
        for _ in range(3): self.assertFalse(self.step(self.img)[1])
    def test_one_no_history(self):
        im=self.pair();im[:,640:]=0
        for _ in range(3):self.assertFalse(self.step(im)[1])
    def test_offcenter(self):
        with patch.object(V,'centro_naranjas',return_value=(58,9)):
            for _ in range(3):
                vel,blind=self.step(self.img);self.assertFalse(blind);self.assertGreater(vel[1],0)
    def test_gap_resets_confirmation(self):
        im=self.pair();self.assertFalse(self.step(im)[1]);self.assertFalse(self.step(self.img)[1]);self.assertFalse(self.step(im)[1]);self.assertTrue(self.step(im)[1])
    def test_far(self):
        with patch.object(V,'centro_naranjas',return_value=(100,0)):
            for _ in range(3):self.assertFalse(self.step(self.img)[1])
    def test_finish_latched(self):
        self.m.modo='FIN';self.assertEqual(self.step(self.pair()),(STOP,False))
class TestCamera(unittest.TestCase):
    def setUp(self):
        from types import SimpleNamespace
        self.m=M.Maestro(BusSim()); self.m.conos=SimpleNamespace(gen=1,ultimo=None,raw=None,error=None,analizar=True,blind_until=None,vel=(0,40,0),until=1,next_frame_after=0); self.m.estado='CONOS'; self.m.t_camara=time.monotonic()-3
    def tearDown(self):self.m.restaurar()
    def test_live_capture_slow_processing(self):
        self.m.conos.raw=(1,1,time.monotonic(),None); self.assertFalse(self.m.observar()); self.m.ciclo();self.assertEqual(self.m.bus.cmd,(0,0,0));self.assertEqual(self.m.conos.vel,STOP)
    def test_capture_lost(self):
        self.m.conos.raw=(1,1,time.monotonic()-3,None)
        with self.assertRaisesRegex(M.Fallo,'captura USB'):self.m.observar()
    def test_processing_timeout(self):
        self.m.t_camara-=4;self.m.conos.raw=(1,1,time.monotonic(),None)
        with self.assertRaisesRegex(M.Fallo,'Procesamiento visual'):self.m.observar()
    def test_committed_cross(self):
        self.m.conos.blind_until=time.monotonic()+8
        with patch.object(self.m,'paso_conos') as step,patch.object(self.m,'observar',side_effect=AssertionError):self.m.ciclo();step.assert_called_once()
if __name__=='__main__':unittest.main(verbosity=2)
