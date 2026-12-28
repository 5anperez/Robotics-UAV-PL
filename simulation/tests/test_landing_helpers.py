"""Run: python -m unittest -v test_landing_helpers.py"""
import unittest
from types import SimpleNamespace
from landing_helpers import land_and_wait, request_land, await_disarm


class FakeVehicle:
    def __init__(self, *, armed=True, mode='GUIDED', disarms_on_wait=True):
        self.armed = armed
        self.mode = SimpleNamespace(name=mode)
        self.disarms_on_wait = disarms_on_wait
        self.mode_calls = 0
        self.wait_calls = 0

    def wait_for_mode(self, mode, timeout):
        self.mode_calls += 1
        self.mode.name = mode

    def wait_for(self, condition, timeout, errmsg):
        self.wait_calls += 1
        if self.disarms_on_wait:
            self.armed = False
        if not condition():
            raise TimeoutError(errmsg)


class LandingHelperTests(unittest.TestCase):
    def test_normal_landing(self):
        v = FakeVehicle()
        land_and_wait(v)
        self.assertFalse(v.armed)
        self.assertEqual(v.mode.name, 'LAND')
        self.assertEqual((v.mode_calls, v.wait_calls), (1, 1))

    def test_already_landing(self):
        v = FakeVehicle(mode='LAND')
        land_and_wait(v)
        self.assertEqual((v.mode_calls, v.wait_calls), (0, 1))

    def test_already_disarmed(self):
        v = FakeVehicle(armed=False)
        land_and_wait(v)
        self.assertEqual((v.mode_calls, v.wait_calls), (0, 0))

    def test_timeout_is_not_reported_as_success(self):
        v = FakeVehicle(disarms_on_wait=False)
        with self.assertRaises(TimeoutError):
            land_and_wait(v, disarm_timeout_s=0.01)
        self.assertTrue(v.armed)
        self.assertEqual(v.mode.name, 'LAND')

    def test_split_interfaces(self):
        v = FakeVehicle()
        request_land(v)
        self.assertTrue(v.armed)
        await_disarm(v)
        self.assertFalse(v.armed)


if __name__ == '__main__':
    unittest.main()
