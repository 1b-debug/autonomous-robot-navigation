"""防止漏计失败、把未执行当作成功或用不配对记录比较时间。"""
import unittest
from compare_navigation import paired
from replay_navigation import verify

def trial(ok,sec):
    return dict(success=ok,duration=sec,contact=False,timeout_wall=False,timeout_goal=False,
                accepted=True,penalty=sec if ok else 75,dispatch=dict(duration=sec))

class PairTest(unittest.TestCase):
    def test_denominators(self):
        data={1:dict(a=trial(True,12),b=trial(True,15)),
              2:dict(a=trial(False,1),b=trial(True,21)),
              3:dict(a=trial(False,20),b=trial(False,2))}
        data[3]['a']['timeout_wall']=True
        data[3]['a']['accepted']=False
        score=paired(data,['a','b'])
        self.assertEqual(score['b']['common'],1)
        self.assertEqual(score['b']['paired_ratio'],1.25)
        self.assertEqual(score['b']['paired_penalty_s'],-17)
        self.assertEqual(score['a']['n'],3)
        self.assertEqual(score['a']['timed_out'],1)
        self.assertEqual(score['a']['returned'],2)

    def test_missing(self):
        with self.assertRaises(ValueError):
            paired({0:dict(a=trial(True,4))},['a','b'])

    def test_false_success(self):
        row=dict(id='a',success=True,accepted=False,witness=None,penalty=0,seed=3,
                 scene='M01',mission='standard',strategy='fixed',fault='clean',
                 controller='mppi',planner='navfn')
        args='--seed 3 --scene M01 --mission standard --strategy fixed --fault clean --controller mppi --planner navfn'
        with self.assertRaisesRegex(ValueError,'判定不符'):
            verify(row,dict(id='a',args=args.split()))
