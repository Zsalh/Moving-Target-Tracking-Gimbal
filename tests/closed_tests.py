"""Run via python run_all.py --test. No dependency on pytest."""
import math
import unittest
import numpy as np
from plant.closed import (Host, Input, SampledBase, settings, simulate, metrics)
from plant.motion import BaseMotion
from plant.gimbal import Gimbal
from plant.sensors import Camera, imu_noise

CFG = settings()


class Model(unittest.TestCase):
    def test_mount_rates_are_body_derivative(self):
        base = BaseMotion(CFG['base']['shake_turn'])
        g = Gimbal(CFG['gimbal'], base, .73, -.24)
        g.x[1], g.x[3] = .4, -.14
        R = np.array(g.camera_attitude())
        omega = g.camera_rates()
        self.assertGreater(np.linalg.norm(np.subtract(omega, base.body_rates(0))), .1)
        g.step(1e-7)
        skew = R.T @ (np.array(g.camera_attitude())-R)/1e-7
        np.testing.assert_allclose([skew[2,1],skew[0,2],skew[1,0]], omega, atol=2e-6)

    def test_rate_table(self):
        spec = CFG['base']['shake_turn']
        base, fast = BaseMotion(spec), SampledBase(spec, 3000, .0005)
        for i in range(0,12000,37):
            t = i*.00025
            np.testing.assert_allclose(fast.body_rates(t),base.body_rates(t),atol=1e-13)

    def test_camera_round_trip_and_bounds(self):
        c = Camera(CFG, 4000, np.random.default_rng(5))
        errors = []
        for i, u in enumerate(np.linspace(-.45,.45,180)):
            ray = (1,u,-.25*np.cos(i/20))
            v = c.detect(c.render(c.project(ray),i))
            errors.append(np.linalg.norm(np.subtract(v,ray[1:]))*c.f)
        print('Mean interior detector error (px)',np.mean(errors))
        self.assertLess(np.mean(errors),.5)
        for ray in [(-1,0,0),(1,1,0),(1,0,1)]:
            self.assertIsNone(c.project(ray))
        self.assertIsNone(c.detect(c.render(None,0)))

    def test_white_density(self):
        n = imu_noise(CFG,100000,np.random.default_rng(7))
        recovered = np.std(np.diff(n,axis=0),axis=0)/np.sqrt(1000)
        np.testing.assert_allclose(recovered, np.repeat([math.radians(.0028),.000070],3),rtol=.02)


class Firmware(unittest.TestCase):
    def test_yaw_drift_and_gravity_correction(self):
        host = Host()
        for i in range(5001):
            u = host(Input(i,1,-1,0,0,.01,0,0,-1))
        self.assertAlmostEqual(math.atan2(u.y,u.x), .05, places=5)
        for i in range(5001):
            u = host(Input(i,1,-1,0,0,0,.1 if i==0 else 0,0,-1))
        self.assertLess(abs(u.z),.005)

    def test_history_and_timestamp_guard(self):
        host = Host()
        for i in range(201):
            u = host(Input(i,3,160 if i==200 else -1,0,0,1,0,0,-1))
        self.assertEqual(u.last,160)
        self.assertAlmostEqual(u.cp,-21*math.sin(.04), places=4)
        for i,stamp in enumerate([160,159,0,300],201):
            u = host(Input(i,3,stamp,0,0,1,0,0,-1))
            self.assertEqual(u.last,160)
        for i in range(205,321):
            u = host(Input(i,3,-1,0,0,1,0,0,-1))
        self.assertEqual(u.cp,0.)

    def test_antiwindup(self):
        host = Host()
        for i in range(500):
            u = host(Input(i,1,-1,0,-5,-5,0,0,-1))
            self.assertAlmostEqual(u.pan,.08)
            self.assertAlmostEqual(u.tilt,.08)
        u = host(Input(500,1,-1,0,0,0,0,0,-1))
        self.assertEqual((u.pan,u.tilt),(0.,0.))

    def test_zero_delay_ablation(self):
        c = settings()
        c['camera']['delay_ms'] = 0
        a,b = (simulate(c,mode=m,duration=2) for m in ('late','aligned'))
        for k in set(a)-{'host_ns'}:
            np.testing.assert_array_equal(a[k],b[k])

    def test_loss_is_counted(self):
        d = simulate(CFG,'exit',duration=4)
        score = metrics(CFG,d,1)
        self.assertAlmostEqual(score['outside_s'],1.)
        self.assertGreater(score['stale_s'],.8)
        self.assertGreater(score['rms_deg'],35)
        self.assertLess(d['los'][-1],.5)

    def test_step_size_convergence(self):
        c = settings()
        a = simulate(c,duration=2)
        c['sim']['plant_dt'] /= 2
        b = simulate(c,duration=2)
        self.assertLess(abs(metrics(c,a,1)['rms_deg']-metrics(c,b,1)['rms_deg']),.005)

    def test_determinism_and_alignment(self):
        a,b = (simulate(CFG,duration=2.5) for _ in range(2))
        for k in set(a)-{'host_ns'}:
            np.testing.assert_array_equal(a[k],b[k])
        self.assertLess(metrics(CFG,a,1)['p95_deg'],.25)
        self.assertGreater(metrics(CFG,a)['rms_deg'],.5)

    def test_startup_search(self):
        c = settings()
        c['base']['shake_turn'] = {'yaw':{'offset_deg':30}}
        a,b = (simulate(c,mode=m,duration=2) for m in ('aligned','search'))
        self.assertTrue(a['outside'].all())
        self.assertLess(metrics(c,b,1)['p95_deg'],.25)
