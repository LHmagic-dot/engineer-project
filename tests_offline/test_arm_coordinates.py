import unittest
from arm_coordinates import LinearAxis, ArmFrame, stopped_sample

class ArmCoordinates(unittest.TestCase):
    def test_bidirectional_and_limits(self):
        lift=LinearAxis(100,3,3700,13)
        extend=LinearAxis(20,50,-1780,80)
        frame=ArmFrame(lift,extend,0.1,-15,20)
        self.assertEqual(frame.preview(0,8,65), (0.1,1900,-880))
        self.assertEqual(frame.preview(-15,3,80)[1:], (100,-1780))
        for bad in ((-16,5,55),(21,6,75),(0,2.99,70),(0,5,81),(0,float('nan'),55)):
            with self.assertRaises(ValueError):frame.preview(*bad)
        for bad in ((0,0,0,1),(0,1,10,1),(0,1,10,None),(1,0,2,float('inf'))):
            with self.assertRaises(ValueError):LinearAxis(*bad)

    def test_read_only_pair(self):
        a='UT,pf=0,cf=0,yf=0,sv=03,pv=03,ys=9,yv=1,stop=00,s0=0,s1=0,yvel=1,yp=125,pm0=370,pn0=0,pm1=40,pn1=1,st0=200,st1=210,pt0=212,pt1=230,yrx=195'
        b=a.replace('=2','=4').replace('=195','=395')
        self.assertEqual(stopped_sample(a,b), (0.125,370,-40))
        for line in (a,b.replace('s0=0','s0=1'),b.replace('pn1=1','pn1=2'),b.replace('=410','=210'),
                     b.replace('pv=03','pv=02'),b.replace('ys=9','ys=5'),b.replace('pm1=40','pm1=400')):
            with self.assertRaises(ValueError):stopped_sample(a,line)

if __name__=='__main__':unittest.main()
