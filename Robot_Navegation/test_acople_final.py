"""Pruebas sin hardware. Ejecutar dentro de la carpeta del proyecto actualizado."""
import unittest, time, math
from unittest.mock import patch
from dataclasses import replace
import cv2
import numpy as np
import main as M
from acople_final import AcopleFinal, STOP
from simulador import CameraSim
from interfaz import Worker
M.configurar()

def r(t,i,x=22.,y=0.,ident=1,gen=0,det=True):
    return (i,gen,None,{'aruco':{'id_objetivo':ident,'detectado':det,'pose_estable':{'x_cm':x,'y_cm':y}}},None,t)

class AcopleTests(unittest.TestCase):
    def setUp(self): self.a=AcopleFinal(0.)
    def p(self,t,frame,lecturas=(),gen=0): return self.a.paso(t,frame,gen,lecturas,1,70.)
    def test_sin_marcador(self):
        for t in range(10): self.assertEqual(self.p(t,None,[(200,0,'ToF')]),(STOP,False))
    def test_id_incorrecto(self): self.assertEqual(self.p(0.,r(0.,1,ident=7)),(STOP,False))
    def test_aproximar(self): self.assertGreater(self.p(0.,r(0.,1,40))[0][0],0)
    def test_centrar(self):
        for y in (-8.,8.):
            a=AcopleFinal(0.); v,d=a.paso(0.,r(0.,1,40,y),0,[],1,70.); self.assertEqual(v[0],0);self.assertEqual(v[1],math.copysign(70,y));self.assertFalse(d)
    def test_confirmacion_distinta(self):
        f=r(0.,1); self.assertEqual(self.p(0.,f),(STOP,False));self.assertEqual(self.p(.3,f),(STOP,False));self.assertEqual(self.p(.4,r(.4,2)),(STOP,True))
    def test_descentrado_no_fin(self): self.assertFalse(self.p(0.,r(0.,1,22,7))[1])
    def test_perdida_lejos(self):
        self.p(0.,r(0.,1,60));self.assertEqual(self.p(.1,None,[(200,0,'ToF')]),(STOP,False));self.assertEqual(self.p(.3,None,[(200,0,'ToF')]),(STOP,False))
    def test_perdida_cerca_tof(self):
        self.p(0.,r(0.,1,25));self.assertEqual(self.p(.2,None,[(210,0,'ToF')]),(STOP,False));self.assertEqual(self.p(.4,None,[]),(STOP,False));self.assertEqual(self.p(.6,None,[(210,3,'ToF')]),(STOP,True))
    def test_tof_oblicuo_no_fin(self):
        self.p(0.,r(0.,1,25));self.assertFalse(self.p(.2,None,[(200,25,'ToF')])[1]);self.assertFalse(self.p(.4,None,[(200,-25,'ToF')])[1])
    def test_tof_viejo_no_fin(self):
        self.p(0.,r(0.,1,25));self.assertFalse(self.p(4.,None,[(200,0,'ToF')])[1]);self.assertFalse(self.p(4.2,None,[(200,0,'ToF')])[1])
    def test_no_camara_fresca(self): self.assertEqual(self.p(1.,r(0.,1,40)),(STOP,False))
    def test_perdida_durante_lateral(self):
        self.p(0.,r(0.,1,40,10));self.assertEqual(self.p(.1,None),(STOP,False))
    def test_demasiado_cerca(self):
        with self.assertRaises(RuntimeError): self.p(0.,r(0.,1,15))
    def test_timeout(self):
        with self.assertRaises(RuntimeError): self.p(61.,None)
    def test_cambio_generacion(self):
        self.p(0.,r(0.,1,25));self.assertFalse(self.p(.2,None,[(200,0,'ToF')],1)[1]);self.assertFalse(self.p(.4,None,[(200,0,'ToF')],1)[1])
    def test_fallo_torreta(self): self.assertEqual(self.p(0.,r(0.,1,40),None),(STOP,False))

class CameraAr(CameraSim):
    def __init__(self,*a):
        super().__init__(*a)
        d=cv2.aruco.getPredefinedDictionary(M.V.ARUCO_DICCIONARIO)
        n=round(1500*10/22.)
        marker=cv2.aruco.generateImageMarker(d,1,n) if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(d,1,n)
        f=np.full((720,1280,3),255,np.uint8); y=(720-n)//2;x=(1280-n)//2
        f[y:y+n,x:x+n]=cv2.cvtColor(marker,cv2.COLOR_GRAY2BGR);self.frame=cv2.rotate(f,cv2.ROTATE_180)
    def read(self): time.sleep(.066);return True,self.frame.copy()

class Integracion(unittest.TestCase):
    def test_fin_y_reinicio(self):
        ruta=list(M.RUTA); w=Worker(True)
        try:
            w.camera=M.NavegadorConos(CameraAr)
            # Simulate a JSON where the final aruco flag was accidentally removed.
            route=[replace(n,aruco=False) if n.nombre=='fin' else replace(n) for n in ruta]
            for _ in range(2):
                w.cmd('start',route,'fin');deadline=time.monotonic()+10
                while time.monotonic()<deadline:
                    if w.mode=='IDLE' and w.final_info: break
                    if w.mode=='FAULT': self.fail(w.message)
                    time.sleep(.08)
                self.assertEqual(w.mode,'IDLE');self.assertIn('ArUco ID 1',w.message);self.assertEqual(w.bus.cmd,(0,0,0));self.assertTrue(w.thread.is_alive());self.assertFalse(w.quit.is_set());self.assertEqual(w.snapshot['estado'],'FINALIZADO');self.assertEqual(w.snapshot['node'],len(route)-1)
                w.final_info=None # permit polling to distinguish second completion
        finally:w.quit.set();w.thread.join(3);M.RUTA=ruta

if __name__=='__main__': unittest.main(verbosity=2)
