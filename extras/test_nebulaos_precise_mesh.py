# Tests for extras/nebulaos_precise_mesh.py (#37, 2026-12-07): the
# "Precise bed mesh" switch, remembered, and the probe parameters it gives
# START_PRINT and Auto Calibration; plus both remembered switches together
# (bed soak + precise mesh chain their SET_PIN wrappers).
#
# Run from the repository root: python3 -m unittest extras.test_nebulaos_precise_mesh -v
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import os
import shutil
import tempfile
import unittest

from . import prtouch_test_support as fake
from . import nebulaos_bed_soak as bs
from . import nebulaos_precise_mesh as pm
from .test_nebulaos_bed_soak import PinGCode, CallbackReactor, set_pin


class FakeOutputPin:
    """[output_pin X] status, read from what the fake SET_PIN stored."""
    def __init__(self, gcode, name):
        self.gcode = gcode
        self.name = name

    def get_status(self, eventtime):
        return {'value': self.gcode.pins.get(self.name, 0.)}


def start(tmpdir, options=None, with_bed_soak=False):
    """A Klipper start: new objects, klippy:ready, callbacks run."""
    printer = fake.FakePrinter()
    printer.reactor = CallbackReactor()
    gcode = PinGCode()
    printer.add_object('gcode', gcode)
    for name in (pm.DEFAULT_PIN, bs.DEFAULT_PIN):
        printer.add_object('output_pin ' + name, FakeOutputPin(gcode, name))
    soak = None
    if with_bed_soak:
        sconfig = fake.FakeConfig(
            {'filename': os.path.join(tmpdir, 'bed_soak.json')},
            section='nebulaos_bed_soak', printer=printer)
        soak = bs.NebulaOSBedSoak(sconfig)
    values = {'filename': os.path.join(tmpdir, 'precise_bed_mesh.json')}
    values.update(options or {})
    config = fake.FakeConfig(values, section='nebulaos_precise_mesh',
                             printer=printer)
    obj = pm.NebulaOSPreciseMesh(config)
    config.assert_all_consumed()
    printer.send_event('klippy:ready')
    printer.reactor.run_callbacks()
    return gcode, obj, soak


PRECISE = ("SAMPLES=2 SAMPLES_RESULT=average SAMPLES_TOLERANCE=0.050 "
           "SAMPLES_TOLERANCE_RETRIES=2")


class PreciseMeshTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.path = os.path.join(self.tmpdir, 'precise_bed_mesh.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_off_by_default_gives_no_probe_args(self):
        gcode, obj, _ = start(self.tmpdir)
        status = obj.get_status(0.)
        self.assertFalse(status['enabled'])
        self.assertEqual(status['probe_args'], '')
        self.assertEqual(status['precise_args'], PRECISE)
        self.assertEqual(obj.probe_args(), '')
        self.assertFalse(os.path.exists(self.path))

    def test_on_gives_the_double_tap_args_and_is_remembered(self):
        gcode, obj, _ = start(self.tmpdir)
        set_pin(gcode, pm.DEFAULT_PIN, '1')
        self.assertEqual(obj.probe_args(), PRECISE)
        with open(self.path) as fh:
            self.assertEqual(json.load(fh), {'enabled': True})
        gcode, obj, _ = start(self.tmpdir)                # Klipper restart
        self.assertEqual(gcode.pins[pm.DEFAULT_PIN], 1.)
        self.assertEqual(obj.get_status(0.)['probe_args'], PRECISE)
        set_pin(gcode, pm.DEFAULT_PIN, '0')
        self.assertEqual(obj.probe_args(), '')
        gcode, obj, _ = start(self.tmpdir)
        self.assertNotIn(pm.DEFAULT_PIN, gcode.pins)

    def test_options_change_the_args(self):
        gcode, obj, _ = start(self.tmpdir, {
            'samples': '3', 'samples_tolerance': '0.025',
            'samples_tolerance_retries': '1'})
        self.assertEqual(obj.precise_args,
                         "SAMPLES=3 SAMPLES_RESULT=average "
                         "SAMPLES_TOLERANCE=0.025 SAMPLES_TOLERANCE_RETRIES=1")

    def test_bad_options_are_config_errors(self):
        for opts in ({'samples': '1'}, {'samples_tolerance': '0'},
                     {'samples_tolerance_retries': '-1'}):
            with self.assertRaises(Exception, msg=opts):
                start(self.tmpdir, opts)

    def test_missing_pin_is_off(self):
        gcode, obj, _ = start(self.tmpdir, {'pin': 'No_Such_Pin'})
        self.assertEqual(obj.probe_args(), '')

    def test_both_switches_chain_and_save_only_their_own_pin(self):
        gcode, obj, soak = start(self.tmpdir, with_bed_soak=True)
        set_pin(gcode, bs.DEFAULT_PIN, '1')
        self.assertTrue(soak.enabled)
        self.assertFalse(obj.enabled)
        self.assertFalse(os.path.exists(self.path))
        set_pin(gcode, pm.DEFAULT_PIN, '1')
        self.assertTrue(obj.enabled)
        set_pin(gcode, 'fan0', '0.5')                      # passes through
        self.assertEqual(gcode.pins['fan0'], .5)
        gcode, obj, soak = start(self.tmpdir, with_bed_soak=True)
        self.assertEqual(gcode.pins[bs.DEFAULT_PIN], 1.)
        self.assertEqual(gcode.pins[pm.DEFAULT_PIN], 1.)
        set_pin(gcode, bs.DEFAULT_PIN, '0')
        gcode, obj, soak = start(self.tmpdir, with_bed_soak=True)
        self.assertNotIn(bs.DEFAULT_PIN, gcode.pins)
        self.assertEqual(gcode.pins[pm.DEFAULT_PIN], 1.)

    def test_bad_file_is_off_with_a_warning(self):
        with open(self.path, 'w') as fh:
            fh.write('{"enabled": "yes"}')
        gcode, obj, _ = start(self.tmpdir)
        self.assertFalse(obj.enabled)
        self.assertTrue(any('Precise bed mesh' in m and 'switch is off' in m
                            for m in gcode.info))


if __name__ == '__main__':
    unittest.main()
