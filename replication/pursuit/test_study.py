import math
import unittest
from study import PATH, DISK, closest, command, gap, motion, target


class TestStudy(unittest.TestCase):
    def test_wheel_scales(self):
        self.assertEqual(motion((0,0,0),10,10,1),(.6,0.,0.))
        self.assertAlmostEqual(motion((0,0,0),-1,1,1)[2],.4)
        x,y,a=motion((0,0,0),0,10,math.pi/4)
        self.assertAlmostEqual(a,math.pi/2)
        self.assertAlmostEqual(x,.15)
        self.assertAlmostEqual(y,.15)

    def test_geometry(self):
        self.assertAlmostEqual(gap(0,0),.69)
        self.assertAlmostEqual(closest(-3.,.1)[0],.1)
        self.assertAlmostEqual(math.dist(target(-3.,0.,1.2),(-3.,0)),1.2)
        for (x,y),(a,b) in zip(PATH,PATH[1:]):
            for i in range(101):
                self.assertGreater(gap(x+(a-x)*i/100,y+(b-y)*i/100),DISK)

    def test_pursuit_variants(self):
        for method,look in [('PP',1.2),('APP',.4),('RPP',.4)]:
            self.assertAlmostEqual(command(method,(-3.,0.,0.),.4)[4],look)
        self.assertLess(command('RPP',(.25,.32,0.),.7)[0],
                        command('APP',(.25,.32,0.),.7)[0])
        self.assertEqual(command('PP',(.25,.45,0.),.7)[-1],1)
        self.assertEqual(command('APP',(3.3,0.,0.),.1)[:2],(0.,0.))


if __name__=='__main__':
    unittest.main()
