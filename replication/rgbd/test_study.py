"""离线评分器人工构造样例，非研究数据。"""
import tempfile
from pathlib import Path
import unittest
import numpy as np
from study import evaluate

class Check(unittest.TestCase):
    def test_common(self):
        with tempfile.TemporaryDirectory(dir='.') as d:
            p=Path(d)
            truth=p/'truth'
            truth.write_text('name,t,x,y,z\nrover01,0,-2.5,0,0\nrover01,.05,-2.4,0,0\nrover01,.1,-2.3,0,0\n')
            a,b=p/'a',p/'b'
            header='t,ok,x,y,z,ms\n0,1,0,0,0,1\n'
            a.write_text(header+'.025,0,,,,3\n.1,1,.2,0,0,2\n')
            b.write_text(header+'.025,1,.05,0,0,2\n.1,1,.2,0,.1,3\n')
            t=np.array([0,.025,.1])
            r=evaluate(a,b,t,truth)
            self.assertEqual(r['common'],2)
            self.assertAlmostEqual(r['F2F']['lost_s'],.075)
            self.assertAlmostEqual(r['F2F']['common_ate_m'],0)
            self.assertAlmostEqual(r['F2M']['common_ate_m'],.1/2**.5)
            self.assertAlmostEqual(r['F2M']['own_ate_m'],.1/3**.5)
            with self.assertRaises(AssertionError):
                evaluate(a,b,t+.001,truth)

if __name__=='__main__':
    unittest.main()
