"""边界、代价、单调性、配对和不可达情况的单元测试。"""
import json
import math
import unittest
from study import HERE, boxes, clear, draws, search, STEP


class StudyTests(unittest.TestCase):
    def test_collision(self):
        box=[(-1,1,-1,1)]
        for a,b,ok in [
            ((-2,0),(2,0),False), ((0,2),(0,-2),False),
            ((-2,1),(2,1),False), ((-2,0),(0,2),False),
            ((-2,.1),(0,2.1),True), ((0,0),(0,0),False),
            ((2,2),(2,2),True), ((-1,-1),(-1,-1),False)
        ]:
            self.assertEqual(clear(a,b,box),ok)
            self.assertEqual(clear(b,a,box),ok)

    def test_blocked(self):
        for star in (True,False):
            result=search((-2,0),(2,0),[(-1,1,-4,4)],[(2,0)]*50,star)
            self.assertFalse(result['improvements'])

    def test_development_seed(self):
        obs=list(boxes(json.loads((HERE/'geometry.json').read_text())))
        samples=list(draws(702,obs))
        self.assertEqual(samples,list(draws(702,obs)))
        results=[search((-2,0),(2,0),obs,samples,star) for star in (False,True)]
        self.assertEqual(results[0]['nodes'],results[1]['nodes'])
        self.assertGreater(results[1]['rewires'],0)
        for result in results:
            old=math.inf
            for _,cost,path in result['improvements']:
                self.assertLess(cost,old)
                old=cost
                self.assertAlmostEqual(cost,sum(math.dist(p,q) for p,q in zip(path,path[1:])))
                self.assertGreaterEqual(cost,4.-1e-10)
                self.assertTrue(all(clear(a,b,obs) and math.dist(a,b)<=STEP+1e-10
                                    for a,b in zip(path,path[1:])))
        self.assertLessEqual(results[1]['improvements'][-1][1],
                             results[0]['improvements'][-1][1]+1e-9)


if __name__=='__main__':
    unittest.main()
