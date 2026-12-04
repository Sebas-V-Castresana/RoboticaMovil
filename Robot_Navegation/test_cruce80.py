import unittest
from unittest.mock import patch
import test_continuidad as T
import main as M
V=M.V

class TestCruce80(T.Tests):
    # Reuse the virtual bus fixture but run only new cases at the new threshold.
    def setUp(self):
        super().setUp()
        p=patch.object(V,'DISPARO_ANTICIPADO_CM',80.);p.start();self.addCleanup(p.stop)
    def test_70_bus(self):
        m,c,b=self.setup_maestro();i=m.i
        self.fresh(c,1,dict(x_cm=70,y_cm=0,yaw_deg=0));m.tomar_vision('test 70 cm');m.ciclo()
        self.assertEqual(b.cmd,(80,0,0));self.assertAlmostEqual(c.blind_until-self.clock.t,8.75)
        c.ultimo=None;c.raw=None;c.error='camera unavailable after commitment'
        end=c.blind_until
        while self.clock.t+.1<end:
            self.clock.t+=.1;m.ciclo();self.assertEqual(b.cmd,(80,0,0))
        self.clock.t=end;m.ciclo();self.assertEqual(b.cmd,(0,0,0));self.assertEqual(m.i,i+1)
    def test_80_distance(self):
        m=V.Maniobra();self.assertTrue(self.manstep(m,gate=dict(x_cm=80,y_cm=2))[1]);self.assertEqual(m.distancia_cruce_cm,80)
    def test_65_distance(self):
        m=V.Maniobra();self.assertTrue(self.manstep(m,gate=dict(x_cm=65,y_cm=0))[1]);self.assertEqual(m.distancia_cruce_cm,65)
    def test_70_orange_only(self):
        m=V.Maniobra()
        with patch.object(V,'centro_naranjas',return_value=(70,1)):
            self.assertFalse(self.manstep(m)[1]);self.clock.t+=.1;self.assertTrue(self.manstep(m)[1]);self.assertEqual(m.distancia_cruce_cm,70)
    def test_70_offcenter(self):
        m,c,b=self.setup_maestro();m.tomar_vision('test');self.fresh(c,1,dict(x_cm=70,y_cm=8,yaw_deg=0));m.ciclo();self.assertEqual(b.cmd,(0,80,0));self.assertIsNone(c.blind_until)
    def test_81_no_early(self):
        m=V.Maniobra();self.assertFalse(self.manstep(m,gate=dict(x_cm=81,y_cm=0))[1]);self.clock.t+=.2;self.assertFalse(self.manstep(m)[1])
    def test_no_reference(self):
        m=V.Maniobra();self.assertFalse(self.manstep(m)[1])

# The inherited legacy cases are exercised separately with the legacy threshold.
for name in list(vars(T.Tests)):
    if name.startswith('test_'):
        setattr(TestCruce80,name,None)
if __name__=='__main__':unittest.main(verbosity=2)
