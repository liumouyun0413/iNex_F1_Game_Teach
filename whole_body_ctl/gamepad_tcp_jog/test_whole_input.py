import unittest
from types import SimpleNamespace
from whole_input import Router, Intent


class Mapping(unittest.TestCase):
    def setUp(self):
        self.router = Router()
        self.s = SimpleNamespace(connected=True, ts=1., buttons=[0]*11, axes=[0.]*6, hats=[(0,0)])
        self.tick()

    def tick(self, com='OK', busy=False, mode=True, feedback=True):
        return self.router.sample(self.s, 1., com, busy, mode, feedback)

    def test_base(self):
        self.s.axes[:4] = [-1.,-1.,0.,-1.]
        self.assertEqual(self.tick().base, (.3,.3,.5))
        for gate in ('WARN','STOP','UNKNOWN'):
            self.assertEqual(self.tick(gate).base, (0.,0.,0.))
        self.assertEqual(self.tick(), Intent())

    def test_modes(self):
        self.s.buttons[4] = 1; self.s.axes[0] = 1.; self.s.hats=[(0,1)]
        self.assertEqual(self.tick(), Intent(arms=True))
        self.s.buttons[4] = 0
        self.assertEqual(self.tick(), Intent())
        self.s.hats=[(0,0)]; self.assertEqual(self.tick(), Intent())
        self.s.axes[0]=0.; self.tick(); self.s.axes[0]=1.
        self.assertEqual(self.tick().base[1], -.3)

    def test_waist(self):
        self.s.hats = [(0,1)]; self.assertEqual(self.tick().waist, 1)
        self.assertEqual(self.tick().waist, 0)
        self.s.hats=[(0,0)]; self.tick(); self.s.hats=[(0,-1)]
        self.assertEqual(self.tick('WARN').waist,-1)
        self.s.hats=[(0,0)]; self.tick(); self.s.hats=[(0,1)]
        self.assertEqual(self.tick('WARN').waist,0)
        self.assertEqual(self.tick().waist,0)

    def test_reset(self):
        self.s.buttons[0]=1; self.assertTrue(self.tick().reset)
        self.assertFalse(self.tick().reset)
        self.assertEqual(self.tick(busy=True),Intent())
        self.assertEqual(self.tick(),Intent())

    def test_grip(self):
        self.s.axes[2]=1.; self.assertEqual(self.tick().grip,-1)
        self.s.axes[5]=1.; self.assertEqual(self.tick().grip,0)
        self.s.axes[2]=0.; self.assertEqual(self.tick().grip,1)
        self.assertEqual(self.tick(feedback=False),Intent())
        self.assertEqual(self.tick(),Intent())

    def test_reconnect(self):
        self.s.buttons[0]=1; self.s.ts=0.; self.assertEqual(self.tick(),Intent())
        self.s.ts=1.; self.assertEqual(self.tick(),Intent())
        self.s.buttons[0]=0; self.tick(); self.s.buttons[0]=1
        self.assertTrue(self.tick().reset)

    def test_no_manual_ack(self):
        self.s.axes[1]=-1.; self.assertEqual(self.tick(mode=False), Intent())
        self.assertEqual(self.tick(), Intent())


if __name__ == '__main__':
    unittest.main()