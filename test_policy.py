"""策略和任务的纯计算回归检查。"""
import unittest
from policy import bounded, limits, triggers
from missions import velocity

class TestPolicy(unittest.TestCase):
    def test_independent(self):
        self.assertEqual(triggers(.029,.21),(0,0))
        self.assertEqual(triggers(.030,.22),(1,0))
        self.assertEqual(triggers(.049,.41),(1,2))
        self.assertEqual(triggers(.05,.21),(2,0))
        self.assertEqual(triggers(0.,.3),(0,1))
    def test_ablation(self):
        for mode,expected in [('fixed',(.44,.7)),('matched',(.34,.7)),('slow',(.24,.7)),
                              ('speed',(.24,.7)),('inflate',(.44,.9)),('adaptive',(.24,.9))]:
            self.assertEqual(limits(mode,.051,.03),expected)
            self.assertEqual(limits(mode,.01,.42),expected)
        self.assertEqual(limits('adaptive',.01,.01),(.44,.7))
        self.assertRaises(ValueError,limits,'missing',.02,0.)
    def test_clamp(self):
        self.assertEqual(bounded(.7,3,.24),(.24,1.9))
        self.assertEqual(bounded(-.8,-3,.44),(-.35,-1.9))
        self.assertEqual(bounded(float('nan'),.5,.44),(0.,0.))
    def test_closure(self):
        m=dict(speed_m_s=.33,cross_s=5.,wait_s=10.)
        self.assertEqual([velocity(m,t) for t in [-1,0,5,14,15,20]],[0.,.33,0.,0.,-.33,0.])
        self.assertAlmostEqual(sum(velocity(m,t/10) for t in range(201)),0.)

if __name__=='__main__':
    unittest.main()
