# Tests for extras/nebulaos_calibration.py (Phase 2 calibration-framework
# mission; contact-safety stabilization, corrected) - the NebulaOS
# calibration coordinator: NEBULAOS_Z_OFFSET_CALIBRATE (LOAD_CELL only -
# manual users call pristine upstream PROBE_CALIBRATE directly) and
# NEBULAOS_CALIBRATION_STATUS. The PID-default-target and bed-mesh-named-
# profile Python wrappers have been removed (upstream-first cleanup -
# see nebulaos_calibration.py's own header for why the bed-mesh one was a
# real duplication: pinned BED_MESH_CALIBRATE PROFILE=<name> already does
# exactly what the wrapper did).
#
# Deliberately stubs nebulaos_probe_pair.measure_probe_nozzle_pair() itself
# (already independently tested for sign/coordinate/envelope correctness
# in test_nebulaos_probe_pair.py) - what THIS file proves is the
# coordinator's OWN logic: preflight gating, magnitude/finite validation,
# the live probe-offset adapter (including forwarding the CURRENT
# probe_z_offset and the two new envelope constants unchanged), configfile
# staging, and command delegation.
#
# Run from klippy/: python3 -m unittest extras.test_nebulaos_calibration -v
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import atexit
import io
import os
import shutil
import sys
import tempfile
import types
import unittest

# G104/G105: every coordinator built here keeps its calibration history in
# a private temp file (never the real /usr/data default) unless the test
# sets journal_path (history beside it) or history_path itself.
_HISTORY_TMP = tempfile.mkdtemp()
atexit.register(shutil.rmtree, _HISTORY_TMP, True)
_HISTORY_N = [0]


def _isolate_history(values):
    if 'history_path' in values or 'journal_path' in values:
        return
    _HISTORY_N[0] += 1
    values['history_path'] = os.path.join(
        _HISTORY_TMP, 'history_%d.json' % (_HISTORY_N[0],))

from . import prtouch_test_support as fake

if 'extras.probe' not in sys.modules:
    _placeholder = types.ModuleType('extras.probe')
    _placeholder.run_single_probe = lambda probe_obj, gcmd: None
    sys.modules['extras.probe'] = _placeholder

from . import nebulaos_calibration
from . import nebulaos_probe_pair


class FakeProbeOffsets:
    def __init__(self, x_offset, y_offset, z_offset):
        self.x_offset = x_offset
        self.y_offset = y_offset
        self.z_offset = z_offset


class FakeCmdHelper:
    def __init__(self, name):
        self.name = name


class FakeProbeObj:
    """Stands in for the real registered 'probe' object (PrinterBLTouch),
    modeling exactly the three attributes nebulaos_calibration.py's live
    adapter depends on - probe_offsets.z_offset (mutable, the CURRENT
    prior this whole workflow is refining), probe_offsets.x_offset/
    y_offset, and cmd_helper.name (for configfile.set()'s section
    argument) - all confirmed directly against the pinned bltouch.py
    source (see that module's own comment). Defaults to a CREDIBLE
    (nonzero) z_offset, matching the real captured hardware state most
    tests in this file assume - tests that specifically need the
    BOOTSTRAP/virgin case pass z_offset=0. explicitly."""

    def __init__(self, x_offset=0., y_offset=27., z_offset=1.795):
        self.probe_offsets = FakeProbeOffsets(x_offset, y_offset, z_offset)
        self.cmd_helper = FakeCmdHelper('bltouch')

    def get_offsets(self, gcmd=None):
        o = self.probe_offsets
        return o.x_offset, o.y_offset, o.z_offset


class FakeZOffsetProbe:
    def __init__(self, is_calibrated=True):
        self._is_calibrated = is_calibrated

    def get_status(self, eventtime):
        return {'is_calibrated': self._is_calibrated}


class FakeZCompensate:
    def __init__(self, home_x, home_y):
        self.home_x = home_x
        self.home_y = home_y


class FakeConfigFile:
    def __init__(self):
        self.set_calls = []

    def set(self, section, option, value):
        self.set_calls.append((section, option, value))


def _build(z_offset_probe=None, probe_obj=None, z_compensate=None,
           config_overrides=None):
    printer = fake.FakePrinter()
    gcode = fake.FakeGCode()
    printer.add_object('gcode', gcode)
    printer.add_object('probe', probe_obj if probe_obj is not None else FakeProbeObj())
    printer.add_object('configfile', FakeConfigFile())
    if z_offset_probe is not None:
        printer.add_object('nebulaos_z_offset_probe', z_offset_probe)
    if z_compensate is not None:
        printer.add_object('z_compensate', z_compensate)

    values = dict(config_overrides or {})
    _isolate_history(values)
    config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
    coordinator = nebulaos_calibration.NebulaOSCalibration(config)
    config.assert_all_consumed()
    return printer, gcode, coordinator


def _accepted_measurement(x, y, probe_trigger_z, nozzle_contact_z,
                           contact_mode='established'):
    repeatability = nebulaos_probe_pair.RepeatabilityResult(
        sample_count=1, accepted_count=1, samples=[], mean=nozzle_contact_z,
        minimum=nozzle_contact_z, maximum=nozzle_contact_z, range=0.0,
        stddev=0.0, accepted=True, rejection_reason=None)
    return nebulaos_probe_pair.PairedMeasurement(
        x=x, y=y, contact_id=1.0, contact_mode=contact_mode,
        predicted_nozzle_contact_z=probe_trigger_z - 1.795,
        commanded_floor_z=probe_trigger_z - 1.795 - 1.0,
        raw_probe_trigger_z=probe_trigger_z,
        raw_nozzle_contact_z=nozzle_contact_z,
        repeatability=repeatability,
        probe_z_offset=probe_trigger_z - nozzle_contact_z,
        accepted=True, rejection_reason=None,
        trigger_force=75.0, force_safety_limit=2000.0, contact_speed=2.0)


def _rejected_measurement(x, y, reason='excessive_fit_delta(9.0>1.0)'):
    repeatability = nebulaos_probe_pair.RepeatabilityResult(
        sample_count=1, accepted_count=0, samples=[], mean=None,
        minimum=None, maximum=None, range=None, stddev=None,
        accepted=False, rejection_reason=reason)
    return nebulaos_probe_pair.PairedMeasurement(
        x=x, y=y, contact_id=1.0, contact_mode='established',
        predicted_nozzle_contact_z=0.2, commanded_floor_z=-0.8,
        raw_probe_trigger_z=2.0,
        raw_nozzle_contact_z=None, repeatability=repeatability,
        probe_z_offset=None, accepted=False, rejection_reason=reason,
        trigger_force=75.0, force_safety_limit=2000.0, contact_speed=2.0)


def _stub_pair(probe_trigger_z, nozzle_contact_z):
    def fake_measure(printer, x, y, probe_x_offset, probe_y_offset,
                      probe_z_offset,
                      horizontal_move_z, z_offset_probe, down_min_z,
                      pro_cnt=1, travel_speed=None, probe_lift_speed=None,
                      established_contact_margin_mm=None,
                      bootstrap_contact_envelope_mm=None,
                      max_abs_fit_delta=None, min_accepted_samples=None,
                      max_repeatability_range=None,
                      max_repeatability_stddev=None):
        return _accepted_measurement(x, y, probe_trigger_z, nozzle_contact_z)
    return fake_measure


class LoadCellHappyPathTest(unittest.TestCase):
    def test_measurement_applied_live_and_staged(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(x_offset=0., y_offset=27., z_offset=1.795)
        zc = FakeZCompensate(home_x=110., home_y=111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.500, nozzle_contact_z=0.831)
        try:
            gcmd = fake.FakeGCmd({})
            coord.cmd_z_offset_calibrate(gcmd)
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig

        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.669, places=9)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(len(configfile.set_calls), 1)
        section, option, value = configfile.set_calls[0]
        self.assertEqual(section, 'bltouch')
        self.assertEqual(option, 'z_offset')
        self.assertAlmostEqual(float(value), 1.669, places=2)
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertAlmostEqual(coord.z_offset_result, 1.669, places=9)
        self.assertIsNone(coord.z_offset_error)

    def test_explicit_xy_override_bypasses_z_compensate(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj()
        printer, gcode, coord = _build(z_probe, probe_obj, z_compensate=None)
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen['xy'] = (x, y)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({'X': '42', 'Y': '99'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(seen['xy'], (42.0, 99.0))

    def test_current_probe_z_offset_forwarded_unchanged(self):
        # The coordinator must forward the CURRENT live probe z_offset
        # (the prior this workflow is refining) exactly as read from
        # probe_obj.get_offsets() - not re-derive or clamp it.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        seen = {}

        def fake_measure(printer_, x, y, probe_x_offset, probe_y_offset,
                          probe_z_offset, *a, **kw):
            seen['probe_z_offset'] = probe_z_offset
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertAlmostEqual(seen['probe_z_offset'], 1.795, places=9)


class LoadCellPreflightTest(unittest.TestCase):
    def test_no_load_cell_configured_raises_and_mentions_probe_calibrate(self):
        printer, gcode, coord = _build(z_offset_probe=None,
                                        z_compensate=FakeZCompensate(110., 111.))
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertIn('PROBE_CALIBRATE', str(ctx.exception))

    def test_uncalibrated_load_cell_raises_and_mentions_probe_calibrate(self):
        z_probe = FakeZOffsetProbe(is_calibrated=False)
        printer, gcode, coord = _build(z_probe, z_compensate=FakeZCompensate(110., 111.))
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        msg = str(ctx.exception)
        self.assertIn('LOAD_CELL_CALIBRATE', msg)
        self.assertIn('PROBE_CALIBRATE', msg)

    def test_no_reference_point_available_raises(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        printer, gcode, coord = _build(z_probe, z_compensate=None)
        with self.assertRaises(fake.CommandError):
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))

    def test_no_method_parameter_accepted_or_needed(self):
        # There is no METHOD= dispatch any more - the command works with
        # a bare gcmd, and passing METHOD= (if a caller still does, out of
        # habit) is simply ignored, not rejected, since gcmd.get() calls
        # for it no longer exist in this handler at all.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, FakeProbeObj(), zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(1.0, 0.5)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({'METHOD': 'LOAD_CELL'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'complete')


class LoadCellValidationTest(unittest.TestCase):
    def test_implausibly_large_correction_is_rejected_and_not_applied(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        # 5mm apart - exceeds the default 2mm max_offset_correction_mm.
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=5.0, nozzle_contact_z=0.0)
        try:
            with self.assertRaises(fake.CommandError) as ctx:
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertIn('max_offset_correction_mm', str(ctx.exception))
        # Must NOT have mutated the live probe offset or staged anything.
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])
        self.assertEqual(coord.z_offset_state, 'error')
        self.assertIn('max_offset_correction_mm', coord.z_offset_error)

    def test_non_finite_measurement_is_rejected(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=float('nan'), nozzle_contact_z=0.0)
        try:
            with self.assertRaises(fake.CommandError):
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)

    def test_custom_max_offset_correction_mm_is_honored(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(
            z_probe, probe_obj, zc,
            config_overrides={'max_offset_correction_mm': '10'})
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=5.0, nozzle_contact_z=0.0)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 5.0, places=9)

    def test_thermal_drift_within_correction_bound_is_accepted(self):
        # Regression test for the max_offset_correction_mm semantics bug
        # (Phase 2 mission §6): a hot absolute z_offset of 2.300mm is past
        # the default 2.0mm bound in isolation, but the prior established
        # calibration is 1.795mm, so the actual CORRECTION this run implies
        # is only 0.505mm - well within max_offset_correction_mm=2.0. This
        # is real thermal-expansion calibration data, not an implausible
        # result, and must be accepted and applied.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.300, nozzle_contact_z=0.0)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 2.300, places=9)

    def test_correction_bound_is_checked_against_prior_not_absolute_value(self):
        # A small absolute value can still be an implausible CORRECTION if
        # the prior is itself large - the bound must track the prior, not
        # a fixed absolute magnitude. Prior 1.795 -> new 0.5 is a -1.295mm
        # correction (within bound, accepted); this pins that the gate is
        # symmetric and prior-relative in both directions.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=0.5, nozzle_contact_z=0.0)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 0.5, places=9)

    def test_correction_exceeding_bound_relative_to_prior_is_still_rejected(self):
        # The fix must not simply stop rejecting anything: a genuinely
        # implausible correction relative to the prior (here +2.205mm from
        # 1.795 to 4.0) must still be refused, and must not stage or apply.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=4.0, nozzle_contact_z=0.0)
        try:
            with self.assertRaises(fake.CommandError) as ctx:
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertIn('max_offset_correction_mm', str(ctx.exception))
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])
        self.assertEqual(coord.z_offset_state, 'error')

    def test_bootstrap_mode_is_not_subject_to_the_correction_bound(self):
        # BOOTSTRAP has no credible prior to correct from (see
        # nebulaos_probe_pair.py's _is_credible_probe_z_offset) -
        # max_offset_correction_mm is a fine-tune bound for refining an
        # ESTABLISHED calibration, and does not apply here. Plausibility
        # for a bootstrap result is measure_probe_nozzle_pair's own
        # bootstrap_contact_envelope_mm, exercised elsewhere.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _accepted_measurement(
                x, y, probe_trigger_z=20.0, nozzle_contact_z=0.0,
                contact_mode='bootstrap')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 20.0, places=9)


class LoadCellRejectionGatingTest(unittest.TestCase):
    """§9: a rejected measurement must never stage a Z-offset, transition
    to COMPLETE, or call SAVE_CONFIG. Also verifies the coordinator's own
    envelope/quality/repeatability config values are passed through to
    measure_probe_nozzle_pair() unchanged (not re-derived a second way)."""

    def test_rejected_measurement_is_not_applied_or_staged(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=0.25)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _rejected_measurement(x, y)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            with self.assertRaises(fake.CommandError) as ctx:
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig

        self.assertIn('measurement rejected', str(ctx.exception))
        self.assertIn('excessive_fit_delta', str(ctx.exception))
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 0.25, places=9)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])
        self.assertEqual(coord.z_offset_state, 'measurement_quality_failure')

    def test_rejection_names_the_reason_of_the_rejected_touches(self):
        # Issue #9: "no_accepted_samples" alone did not say why.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=0.25)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        sample = nebulaos_probe_pair.ContactSample(
            sample_index=0, starting_z=5.0, commanded_floor_z=-1.0,
            raw_trigger_z=-0.49, fitted_contact_z=-0.15, fit_delta=-0.34,
            fit_valid=True, motion_safe=True, accepted=False,
            rejection_reason='excessive_fit_delta(0.3396>0.3000)',
            peak_force_g=None, peak_force_time=None, force_at_trigger_g=None,
            tare_counts=None, predicted_to_raw_trigger_depth=None,
            remaining_margin_to_floor=None)

        def fake_measure(printer_, x, y, *a, **kw):
            m = _rejected_measurement(x, y, reason='no_accepted_samples')
            return m._replace(repeatability=m.repeatability._replace(
                samples=[sample, sample, sample], sample_count=3))
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            with self.assertRaises(fake.CommandError) as ctx:
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        msg = str(ctx.exception)
        self.assertIn('no_accepted_samples (samples: 3 taken, 0 accepted; '
                      'first rejected: excessive_fit_delta(0.3396>0.3000))', msg)

    def test_capability_unqualified_error_sets_distinct_state(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, FakeProbeObj(), zc)

        def fake_measure(printer_, x, y, *a, **kw):
            raise printer_.command_error(
                "CONTACT_SAFETY_LIMIT_UNQUALIFIED: established_contact_"
                "margin_mm is not configured")
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            with self.assertRaises(fake.CommandError):
                coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(coord.z_offset_state, 'capability_unqualified')

    def test_envelope_and_quality_config_passed_through_unchanged(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(
            z_probe, FakeProbeObj(), zc,
            config_overrides={
                'established_contact_margin_mm': '1.5',
                'bootstrap_contact_envelope_mm': '8.0',
                'max_abs_fit_delta': '0.3', 'min_accepted_samples': '2',
                'max_repeatability_range': '0.1', 'max_repeatability_stddev': '0.05'})
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen.update(kw)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertAlmostEqual(seen['established_contact_margin_mm'], 1.5, places=9)
        self.assertAlmostEqual(seen['bootstrap_contact_envelope_mm'], 8.0, places=9)
        self.assertAlmostEqual(seen['max_abs_fit_delta'], 0.3, places=9)
        self.assertEqual(seen['min_accepted_samples'], 2)
        self.assertAlmostEqual(seen['max_repeatability_range'], 0.1, places=9)
        self.assertAlmostEqual(seen['max_repeatability_stddev'], 0.05, places=9)

    def test_qualified_defaults_apply_with_zero_config_overrides(self):
        # Phase 2 mission §7/§8 qualification (2026-09-02): established_
        # contact_margin_mm/max_abs_fit_delta/min_accepted_samples/
        # max_repeatability_range/max_repeatability_stddev/bootstrap_
        # contact_envelope_mm now all have real qualified defaults (1.0,
        # 0.3, 2, 0.15, 0.06, 8.0 - issue #9 since: 0.5 and 5.0 below the
        # CR-Touch reading) and no longer require a
        # qualification-only printer.cfg override to run a calibration at
        # all, in either ESTABLISHED or BOOTSTRAP mode.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, FakeProbeObj(), zc)
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen.update(kw)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertAlmostEqual(seen['established_contact_margin_mm'], 1.0, places=9)
        self.assertAlmostEqual(seen['max_abs_fit_delta'], 0.5, places=9)  # issue #9
        self.assertEqual(seen['min_accepted_samples'], 2)
        self.assertAlmostEqual(seen['max_repeatability_range'], 0.15, places=9)
        self.assertAlmostEqual(seen['max_repeatability_stddev'], 0.06, places=9)
        self.assertAlmostEqual(seen['bootstrap_contact_envelope_mm'], 5.0, places=9)  # issue #9
        self.assertEqual(coord.z_offset_state, 'complete')

    def test_diagnostics_recorded_in_status_after_success(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, FakeProbeObj(), zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(2.0, 0.5)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        status = coord.get_status(0.)
        self.assertEqual(status['z_offset_contact_mode'], 'established')
        self.assertAlmostEqual(
            status['z_offset_predicted_nozzle_contact_z'], 2.0 - 1.795, places=9)
        self.assertEqual(status['z_offset_raw_probe_trigger_z'], 2.0)
        self.assertEqual(status['z_offset_accepted_count'], 1)


class ReferenceXYTest(unittest.TestCase):
    """§11: the canonical reference point now comes from this section's
    own reference_x/reference_y config, not [z_compensate]'s home_x/
    home_y - which stays only as a fallback for an older printer.cfg."""

    def test_configured_reference_xy_used_when_no_explicit_override(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        printer, gcode, coord = _build(
            z_probe, FakeProbeObj(), z_compensate=FakeZCompensate(110., 111.),
            config_overrides={'reference_x': '20', 'reference_y': '25'})
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen['xy'] = (x, y)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(seen['xy'], (20.0, 25.0))

    def test_explicit_gcmd_xy_overrides_configured_reference(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        printer, gcode, coord = _build(
            z_probe, FakeProbeObj(), z_compensate=FakeZCompensate(110., 111.),
            config_overrides={'reference_x': '20', 'reference_y': '25'})
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen['xy'] = (x, y)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({'X': '42', 'Y': '99'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(seen['xy'], (42.0, 99.0))

    def test_falls_back_to_z_compensate_home_xy_when_reference_unset(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        printer, gcode, coord = _build(
            z_probe, FakeProbeObj(), z_compensate=FakeZCompensate(110., 111.))
        seen = {}

        def fake_measure(printer_, x, y, *a, **kw):
            seen['xy'] = (x, y)
            return _accepted_measurement(x, y, 1.0, 0.5)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(seen['xy'], (110.0, 111.0))


class UpstreamFirstCleanupTest(unittest.TestCase):
    """Confirms the removed Python wrappers are genuinely gone, not just
    unregistered - a future re-addition should not silently reintroduce
    the exact duplication this cleanup removed."""

    def test_no_manual_method_handler_exists(self):
        printer, gcode, coord = _build()
        self.assertFalse(hasattr(coord, '_z_offset_calibrate_manual'))

    def test_no_pid_wrapper_methods_exist(self):
        printer, gcode, coord = _build()
        self.assertFalse(hasattr(coord, 'cmd_pid_calibrate_bed'))
        self.assertFalse(hasattr(coord, 'cmd_pid_calibrate_hotend'))

    def test_no_bed_mesh_wrapper_method_exists(self):
        printer, gcode, coord = _build()
        self.assertFalse(hasattr(coord, 'cmd_bed_mesh_calibrate'))

    def test_no_pid_or_bed_mesh_or_manual_commands_registered(self):
        # Mission §11/§12: NEBULAOS_AUTO_CALIBRATE and
        # NEBULAOS_CALIBRATION_CANCEL are real, legitimate NEW commands -
        # this test's job is only to confirm the REMOVED wrapper commands
        # (PID convenience macros, bed-mesh named-profile wrapper, manual
        # METHOD= passthrough) never come back, not that the command set
        # is frozen forever. NEBULAOS_AXIS_TWIST_CALIBRATE is gone
        # entirely (mission §21, final product decision) - automatic Axis
        # Twist is not supported; manual Axis Twist is pristine upstream
        # AXIS_TWIST_COMPENSATION_CALIBRATE, which needs no wrapper here.
        printer, gcode, coord = _build()
        self.assertEqual(
            sorted(gcode.commands.keys()),
            ['NEBULAOS_CALIBRATION_RECORD',
             'NEBULAOS_CALIBRATION_STATUS',
             'NEBULAOS_RAW_CONTACT_COMPARE',
             '_NEBULAOS_AUTO_CALIBRATE',
             '_NEBULAOS_CALIBRATION_CANCEL',
             '_NEBULAOS_ESTEPS_CALIBRATE',
             '_NEBULAOS_ESTEPS_CANCEL',
             '_NEBULAOS_ESTEPS_CONFIRM',
             '_NEBULAOS_INPUT_SHAPER_CALIBRATE',
             '_NEBULAOS_INPUT_SHAPER_CANCEL',
             '_NEBULAOS_Z_OFFSET_CALIBRATE'])

    def test_no_axis_twist_calibrate_command_or_state(self):
        # Mission §21: NEBULAOS_AXIS_TWIST_CALIBRATE and every axis_twist_*
        # status field must be gone completely, not merely hard-blocked.
        printer, gcode, coord = _build()
        self.assertNotIn('NEBULAOS_AXIS_TWIST_CALIBRATE', gcode.commands)
        self.assertFalse(hasattr(coord, 'cmd_axis_twist_calibrate'))
        self.assertFalse(hasattr(coord, 'axis_twist_id'))
        self.assertFalse(hasattr(coord, 'axis_twist_x_state'))
        self.assertFalse(hasattr(coord, 'axis_twist_y_state'))
        status = coord.get_status(0.)
        self.assertNotIn('axis_twist_id', status)
        self.assertNotIn('axis_twist_x_state', status)
        self.assertNotIn('axis_twist_y_state', status)


class SimulateBootstrapTest(unittest.TestCase):
    """Phase 2 mission §8: SIMULATE_BOOTSTRAP=1 ENVELOPE=<mm> qualifies
    the BOOTSTRAP contact path on an already-calibrated unit - see
    nebulaos_calibration.py's _cmd_z_offset_calibrate_simulate_bootstrap()
    docstring for the full rationale."""

    def test_requires_envelope_parameter(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(
                fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1'}))
        self.assertIn('ENVELOPE', str(ctx.exception))

    def test_forces_bootstrap_classification_regardless_of_real_offset(self):
        # probe_obj has a real, credible, already-calibrated z_offset
        # (1.795) - SIMULATE_BOOTSTRAP must still force the BOOTSTRAP path,
        # and must never read this value at all.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)
        seen = {}

        def fake_measure(printer_, x, y, probe_x_offset, probe_y_offset,
                          probe_z_offset, *a, **kw):
            seen['probe_z_offset'] = probe_z_offset
            seen['bootstrap_contact_envelope_mm'] = kw.get(
                'bootstrap_contact_envelope_mm')
            seen['established_contact_margin_mm'] = kw.get(
                'established_contact_margin_mm')
            return _accepted_measurement(
                x, y, probe_trigger_z=2.0, nozzle_contact_z=-5.0,
                contact_mode='bootstrap')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(
                fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1', 'ENVELOPE': '7.0'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertEqual(seen['probe_z_offset'], 0.0)
        self.assertAlmostEqual(seen['bootstrap_contact_envelope_mm'], 7.0, places=9)
        # established_contact_margin_mm is not passed through by the
        # simulation call at all (bootstrap doesn't use it).
        self.assertIsNone(seen['established_contact_margin_mm'])
        # Real probe offset must be completely untouched.
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)

    def test_never_applies_or_stages_result(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _accepted_measurement(
                x, y, probe_trigger_z=2.0, nozzle_contact_z=-5.0,
                contact_mode='bootstrap')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(
                fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1', 'ENVELOPE': '7.0'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])
        # And the REAL z_offset_* status namespace is completely untouched.
        self.assertEqual(coord.z_offset_state, 'idle')
        self.assertIsNone(coord.z_offset_result)
        self.assertEqual(coord.z_offset_id, 0)

    def test_result_recorded_in_bootstrap_sim_status_namespace(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _accepted_measurement(
                x, y, probe_trigger_z=2.0, nozzle_contact_z=-5.0,
                contact_mode='bootstrap')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            coord.cmd_z_offset_calibrate(
                fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1', 'ENVELOPE': '7.0'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        status = coord.get_status(0.)
        self.assertEqual(status['bootstrap_sim_state'], 'complete')
        self.assertEqual(status['bootstrap_sim_id'], 1)
        self.assertAlmostEqual(status['bootstrap_sim_result'], 7.0, places=9)
        self.assertAlmostEqual(status['bootstrap_sim_envelope_mm'], 7.0, places=9)
        self.assertIsNone(status['bootstrap_sim_error'])

    def test_rejected_measurement_is_not_applied_and_records_error(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _rejected_measurement(x, y)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            with self.assertRaises(fake.CommandError):
                coord.cmd_z_offset_calibrate(
                    fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1', 'ENVELOPE': '7.0'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        status = coord.get_status(0.)
        self.assertEqual(status['bootstrap_sim_state'], 'error')
        self.assertIsNotNone(status['bootstrap_sim_error'])
        self.assertIsNone(status['bootstrap_sim_result'])
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795, places=9)

    def test_unexpected_non_bootstrap_classification_is_an_internal_error(self):
        # Defense in depth: if measure_probe_nozzle_pair ever returned
        # something other than 'bootstrap' for a probe_z_offset=0.0 call,
        # that's a real bug in this simulation path, not a normal
        # rejection - must raise clearly rather than silently accept.
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, probe_obj, zc)

        def fake_measure(printer_, x, y, *a, **kw):
            return _accepted_measurement(
                x, y, probe_trigger_z=2.0, nozzle_contact_z=0.5,
                contact_mode='established')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = fake_measure
        try:
            with self.assertRaises(fake.CommandError) as ctx:
                coord.cmd_z_offset_calibrate(
                    fake.FakeGCmd({'SIMULATE_BOOTSTRAP': '1', 'ENVELOPE': '7.0'}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        self.assertIn('internal error', str(ctx.exception))


class StatusTest(unittest.TestCase):
    def test_get_status_reflects_last_result(self):
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        zc = FakeZCompensate(110., 111.)
        printer, gcode, coord = _build(z_probe, FakeProbeObj(), zc)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(1.5, 0.5)
        try:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        status = coord.get_status(0.)
        self.assertEqual(status['z_offset_state'], 'complete')
        self.assertEqual(status['z_offset_id'], 1)
        self.assertAlmostEqual(status['z_offset_result'], 1.0, places=9)
        self.assertIsNone(status['z_offset_error'])

    def test_status_command_does_not_raise_when_idle(self):
        printer, gcode, coord = _build()
        coord.cmd_calibration_status(fake.FakeGCmd())  # must not raise


# ----------------------------------------------------------------------
# NEBULAOS_AUTO_CALIBRATE / NEBULAOS_CALIBRATION_CANCEL (mission §11/§12)
# ----------------------------------------------------------------------
import os
import shutil
import tempfile

from . import nebulaos_calibration_journal as calibration_journal


class RestartTriggered(Exception):
    """Simulates SAVE_CONFIG's real behavior: in production, klippy
    restarts and cmd_auto_calibrate() never returns from that call at all
    (see its own comment on why the line after it is unreachable in
    practice) - the real success signal a test can observe is what got
    written to the journal and to configfile.set_calls BEFORE this point,
    not a normal return from cmd_auto_calibrate() itself."""
    pass


class DispatchingFakeGCode(fake.FakeGCode):
    """Unlike the plain FakeGCode (inert - records but never executes),
    this dispatches each script's first word to self.commands if a
    handler is registered there, parsing simple KEY=value params.
    Required because cmd_auto_calibrate() deliberately calls OTHER
    commands via run_script_from_command() exactly like a real user would
    - including _NEBULAOS_NOZZLE_CLEAN, which in production is registered
    by a different class (z_compensate.py's ZCompensate) sharing the same
    real gcode object, and _NEBULAOS_Z_OFFSET_CALIBRATE, which IS this same
    coordinator's own already-tested command."""

    def run_script_from_command(self, script):
        self.scripts_run.append(script)
        parts = script.split()
        name = parts[0]
        if name == 'SAVE_CONFIG':
            raise RestartTriggered()
        handler = self.commands.get(name)
        if handler is None:
            return
        params = {}
        for tok in parts[1:]:
            if '=' in tok:
                k, v = tok.split('=', 1)
                params[k] = v
        handler(fake.FakeGCmd(params))


class FakeBedMesh:
    """Stands in for the real registered 'bed_mesh' object. profile_name
    is settable directly by a test to simulate BED_MESH_CALIBRATE having
    already run (that upstream algorithm is out of this module's own test
    scope - see nebulaos_calibration.py's own header). `profiles` models
    upstream's own SAVED-profiles dict (populated from configfile on every
    boot regardless of which one, if any, is currently ACTIVE) - defaults
    to containing profile_name itself (matching real behavior right after
    a calibration run, before any restart); a test proving the post-
    restart "saved but not active" case passes profile_name='' with an
    explicit non-empty `profiles` instead."""

    def __init__(self, profile_name='default', profiles=None):
        self.profile_name = profile_name
        if profiles is not None:
            self.profiles = profiles
        elif profile_name:
            self.profiles = {profile_name: {'points': []}}
        else:
            self.profiles = {}

    def get_status(self, eventtime):
        return {'profile_name': self.profile_name, 'profiles': self.profiles}


def _build_auto_calibrate(z_offset_probe=None, probe_obj=None,
                           bed_mesh=None,
                           config_overrides=None):
    printer = fake.FakePrinter()
    gcode = DispatchingFakeGCode()
    printer.add_object('gcode', gcode)
    printer.add_object('probe', probe_obj if probe_obj is not None else FakeProbeObj())
    printer.add_object('configfile', FakeConfigFile())
    if z_offset_probe is not None:
        printer.add_object('nebulaos_z_offset_probe', z_offset_probe)
    printer.add_object('bed_mesh', bed_mesh if bed_mesh is not None else FakeBedMesh())

    values = dict(config_overrides or {})
    _isolate_history(values)
    values.setdefault('reference_x', '20')
    values.setdefault('reference_y', '25')
    config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
    coordinator = nebulaos_calibration.NebulaOSCalibration(config)
    config.assert_all_consumed()
    return printer, gcode, coordinator


class AutoCalibrateTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _build(self, nozzle_clean_ok=True, extra_overrides=None):
        overrides = {'journal_path': self.journal_path}
        overrides.update(extra_overrides or {})
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.795)
        printer, gcode, coord = _build_auto_calibrate(
            z_probe, probe_obj, config_overrides=overrides)

        def fake_nozzle_clean(gcmd):
            if not nozzle_clean_ok:
                raise fake.CommandError("_NEBULAOS_NOZZLE_CLEAN: simulated failure")
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = fake_nozzle_clean

        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.5, nozzle_contact_z=0.831)
        self.addCleanup(
            setattr, nebulaos_calibration.nebulaos_probe_pair,
            'measure_probe_nozzle_pair', orig)
        return printer, gcode, coord

    def test_full_happy_path_runs_stages_in_order_and_commits(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))

        script_names = [s.split()[0] for s in gcode.scripts_run]
        self.assertEqual(script_names, [
            'G28', 'M140', 'M190', 'SET_GCODE_OFFSET', '_NEBULAOS_NOZZLE_CLEAN',
            'M104', 'M190', 'M109', 'G4',
            '_NEBULAOS_Z_OFFSET_CALIBRATE', 'BED_MESH_CALIBRATE',
            'SAVE_CONFIG',
        ])
        self.assertNotIn('PID_CALIBRATE', script_names)
        # C5: live gcode Z offset zeroed (not moved) before the nozzle clean.
        self.assertEqual(gcode.scripts_run[3], 'SET_GCODE_OFFSET Z=0 MOVE=0')
        # G102 (Run 21): the bed reaches its temperature BEFORE the nozzle
        # clean; establish_thermal_state confirms exact temps (nozzle at
        # z_offset_reference_temp 150C, bed at pid_bed_target 65C).
        self.assertEqual(gcode.scripts_run[1], 'M140 S65.0')
        self.assertEqual(gcode.scripts_run[2], 'M190 S65.0')
        self.assertEqual(gcode.scripts_run[5], 'M104 S150.0')
        self.assertEqual(gcode.scripts_run[6], 'M190 S65.0')
        self.assertEqual(gcode.scripts_run[7], 'M109 S150.0')

        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_COMMIT_REQUESTED)
        self.assertTrue(journal['commit_requested'])
        self.assertTrue(journal['restart_pending'])
        self.assertTrue(journal['verification_pending'])
        self.assertAlmostEqual(
            journal['expected_values']['bltouch.z_offset'], 1.669, places=3)
        self.assertEqual(journal['expected_values']['bed_mesh.profile'], 'default')
        self.assertEqual(coord.auto_calibrate_state, 'running')

    def test_preflight_rejects_missing_load_cell_before_any_motion(self):
        printer, gcode, coord = self._build()
        printer.objects.pop('nebulaos_z_offset_probe')
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, [])
        self.assertEqual(coord.auto_calibrate_state, 'error')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertFalse(journal['commit_requested'])

    def test_nozzle_clean_failure_aborts_before_heating_to_calibration_temp(self):
        printer, gcode, coord = self._build(nozzle_clean_ok=False)
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        script_names = [s.split()[0] for s in gcode.scripts_run]
        self.assertEqual(
            script_names,
            ['G28', 'M140', 'M190', 'SET_GCODE_OFFSET', '_NEBULAOS_NOZZLE_CLEAN',
             'TURN_OFF_HEATERS'])   # the bed was heating: off again
        self.assertNotIn('PID_CALIBRATE', script_names)
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertFalse(journal['commit_requested'])
        self.assertFalse(journal['restart_pending'])

    def test_z_offset_failure_never_reaches_bed_mesh_or_commit(self):
        printer, gcode, coord = self._build()
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            lambda printer_, x, y, *a, **kw: _rejected_measurement(x, y)
        try:
            with self.assertRaises(fake.CommandError):
                coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        script_names = [s.split()[0] for s in gcode.scripts_run]
        self.assertNotIn('BED_MESH_CALIBRATE', script_names)
        self.assertNotIn('SAVE_CONFIG', script_names)
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)

    def test_final_validation_fails_closed_with_no_active_mesh_profile(self):
        printer, gcode, coord = self._build()
        printer.objects['bed_mesh'] = FakeBedMesh(profile_name=None)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertIn('final validation', str(ctx.exception))
        self.assertNotIn('SAVE_CONFIG', [s.split()[0] for s in gcode.scripts_run])
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertFalse(journal['commit_requested'])

    def test_cancel_before_running_is_rejected(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(fake.CommandError):
            coord.cmd_calibration_cancel(fake.FakeGCmd({}))

    def test_cancel_takes_effect_at_next_stage_boundary(self):
        printer, gcode, coord = self._build()
        # Cancel arrives from a stub registered on G28 itself - simulates
        # NEBULAOS_CALIBRATION_CANCEL being called by a separate, real
        # gcode dispatch while the 'home' stage is still in progress
        # (cmd_auto_calibrate() only checks the flag at the NEXT stage
        # boundary - immediately after G28 returns, before starting
        # nozzle_clean - never mid-stage). auto_calibrate_state must already
        # read 'running' at the point CANCEL is accepted, matching a real
        # concurrent CANCEL call's own preflight check.
        def cancel_during_home(gcmd):
            self.assertEqual(coord.auto_calibrate_state, 'running')
            coord.cmd_calibration_cancel(fake.FakeGCmd({}))
        gcode.commands['G28'] = cancel_during_home

        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertIn('cancelled', str(ctx.exception))
        script_names = [s.split()[0] for s in gcode.scripts_run]
        self.assertEqual(script_names, ['G28'])
        self.assertEqual(coord.auto_calibrate_state, 'cancelled')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_CANCELLED)

    def test_cannot_start_second_run_while_one_is_in_progress(self):
        printer, gcode, coord = self._build()
        coord.auto_calibrate_state = 'running'
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))


class NozzleContaminationFixOrderingTest(unittest.TestCase):
    """Mission root-cause fix (2026-09-02/03): a hot nozzle-clean cycle
    biases the load-cell Z-offset contact low by ~0.6mm (nozzle ooze/
    contamination) - see _evidence/phase2-live-full-stack-closure-
    20260902-180602/07-nozzle-contamination-test/ for the live A/B proof.
    Fix is sequencing/thermal-reference only: localized_z_offset must be
    measured at z_offset_reference_temp (150C default), never at the
    extruder's full printing temperature. The contact algorithm and safety
    envelope are untouched by this fix - these tests only prove command
    ORDER and TEMPERATURE, nothing about touch_probe() or
    measure_probe_nozzle_pair()."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _build(self):
        overrides = {'journal_path': self.journal_path}
        z_probe = FakeZOffsetProbe(is_calibrated=True)
        probe_obj = FakeProbeObj(z_offset=1.155)
        printer, gcode, coord = _build_auto_calibrate(
            z_probe, probe_obj, config_overrides=overrides)
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda gcmd: None
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.5, nozzle_contact_z=0.831)
        self.addCleanup(
            setattr, nebulaos_calibration.nebulaos_probe_pair,
            'measure_probe_nozzle_pair', orig)
        return printer, gcode, coord

    def test_exact_stage_order_nozzle_clean_to_localized_z_offset(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        scripts = gcode.scripts_run
        script_names = [s.split()[0] for s in scripts]
        nozzle_clean_idx = script_names.index('_NEBULAOS_NOZZLE_CLEAN')
        z_offset_idx = script_names.index('_NEBULAOS_Z_OFFSET_CALIBRATE')
        sub_sequence = script_names[nozzle_clean_idx:z_offset_idx + 1]
        self.assertEqual(sub_sequence, [
            '_NEBULAOS_NOZZLE_CLEAN',
            'M104', 'M190', 'M109', 'G4',
            '_NEBULAOS_Z_OFFSET_CALIBRATE',
        ])

    def test_reference_temp_is_150_not_230(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        m104 = [s for s in gcode.scripts_run if s.startswith('M104')]
        m109 = [s for s in gcode.scripts_run if s.startswith('M109')]
        self.assertEqual(m104, ['M104 S150.0'])
        self.assertEqual(m109, ['M109 S150.0'])

    def test_no_230_reheat_between_nozzle_clean_and_z_offset(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        scripts = gcode.scripts_run
        nozzle_clean_idx = scripts.index('_NEBULAOS_NOZZLE_CLEAN')
        z_offset_idx = scripts.index('_NEBULAOS_Z_OFFSET_CALIBRATE')
        between = scripts[nozzle_clean_idx + 1:z_offset_idx]
        hotend_commands = [s for s in between if s.startswith(('M104', 'M109'))]
        self.assertEqual(hotend_commands, ['M104 S150.0', 'M109 S150.0'])
        self.assertNotIn('230', ' '.join(hotend_commands))

    def test_no_pid_in_auto_calibrate_sequence(self):
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        pid_calls = [s for s in gcode.scripts_run
                     if s.startswith('PID_CALIBRATE')]
        self.assertEqual(pid_calls, [])

    def test_bed_stays_at_intended_calibration_temp(self):
        # Bed reference is unaffected by the nozzle-temperature fix.
        printer, gcode, coord = self._build()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        m140 = [s for s in gcode.scripts_run if s.startswith('M140')]
        m190 = [s for s in gcode.scripts_run if s.startswith('M190')]
        self.assertEqual(m140, ['M140 S65.0'])
        self.assertEqual(m190, ['M190 S65.0', 'M190 S65.0'])

    def test_z_offset_reference_temp_is_configurable(self):
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(is_calibrated=True),
            FakeProbeObj(z_offset=1.155),
            config_overrides={'journal_path': self.journal_path,
                               'z_offset_reference_temp': '160'})
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda gcmd: None
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.5, nozzle_contact_z=0.831)
        try:
            with self.assertRaises(RestartTriggered):
                coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        finally:
            nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = orig
        m104 = [s for s in gcode.scripts_run if s.startswith('M104')]
        self.assertEqual(m104, ['M104 S160.0'])


class PostRestartVerificationTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _write_pending_journal(self, expected_values):
        j = calibration_journal.new_journal(1, 'auto_calibrate', now=0.0)
        calibration_journal.mark_commit_requested(j, expected_values, now=1.0)
        calibration_journal.write_journal(j, path=self.journal_path)
        return j

    def test_matching_config_after_restart_marks_complete(self):
        self._write_pending_journal(
            {'bltouch.z_offset': 1.234, 'bed_mesh.profile': 'default'})
        probe_obj = FakeProbeObj(z_offset=1.234)
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=probe_obj, bed_mesh=FakeBedMesh(profile_name='default'),
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_COMPLETE)
        self.assertFalse(journal['verification_pending'])
        self.assertEqual(coord.auto_calibrate_state, calibration_journal.STATE_COMPLETE)

    def test_mismatched_z_offset_after_restart_marks_error(self):
        self._write_pending_journal(
            {'bltouch.z_offset': 1.234, 'bed_mesh.profile': 'default'})
        probe_obj = FakeProbeObj(z_offset=9.999)
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=probe_obj, bed_mesh=FakeBedMesh(profile_name='default'),
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertIn('bltouch.z_offset', journal['error'])

    def test_mismatched_bed_mesh_profile_after_restart_marks_error(self):
        self._write_pending_journal(
            {'bltouch.z_offset': 1.234, 'bed_mesh.profile': 'default'})
        probe_obj = FakeProbeObj(z_offset=1.234)
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=probe_obj, bed_mesh=FakeBedMesh(profile_name='some_other_profile'),
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertIn('bed_mesh.profile', journal['error'])

    def test_saved_but_not_currently_active_profile_still_verifies_complete(self):
        # Root-caused live 2026-09-03: upstream bed_mesh does not
        # auto-load any saved profile as ACTIVE at klippy startup on its
        # own (that's a print-time step, e.g. START_PRINT's own explicit
        # BED_MESH_PROFILE LOAD=<name>) - a real AUTO_CALIBRATE run saved
        # a genuine mesh under 'default' (present in bed_mesh's own
        # `profiles` status field after restart) but profile_name/
        # mesh_matrix stayed empty since nothing had loaded it yet. This
        # must verify as COMPLETE, not error - the original check (which
        # compared against profile_name) produced a false-negative here.
        self._write_pending_journal(
            {'bltouch.z_offset': 1.234, 'bed_mesh.profile': 'default'})
        probe_obj = FakeProbeObj(z_offset=1.234)
        bed_mesh = FakeBedMesh(
            profile_name='', profiles={'default': {'points': [[1, 2], [3, 4]]}})
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=probe_obj, bed_mesh=bed_mesh,
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_COMPLETE)
        self.assertIsNone(journal['error'])

    def test_profile_missing_entirely_from_saved_profiles_marks_error(self):
        self._write_pending_journal(
            {'bltouch.z_offset': 1.234, 'bed_mesh.profile': 'default'})
        probe_obj = FakeProbeObj(z_offset=1.234)
        bed_mesh = FakeBedMesh(profile_name='', profiles={})
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=probe_obj, bed_mesh=bed_mesh,
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertIn('bed_mesh.profile', journal['error'])

    def test_no_journal_file_is_a_silent_no_op(self):
        printer, gcode, coord = _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')  # must not raise
        self.assertIsNone(calibration_journal.read_journal(path=self.journal_path))

    def test_already_complete_journal_is_left_untouched(self):
        j = calibration_journal.new_journal(1, 'auto_calibrate', now=0.0)
        calibration_journal.mark_commit_requested(j, {}, now=1.0)
        calibration_journal.mark_verification_result(
            j, success=True, result={}, error=None, now=2.0)
        calibration_journal.write_journal(j, path=self.journal_path)
        before = calibration_journal.read_journal(path=self.journal_path)
        printer, gcode, coord = _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        after = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(before, after)


# ----------------------------------------------------------------------
# NEBULAOS_INPUT_SHAPER_CALIBRATE (mission §13)
# ----------------------------------------------------------------------
class FakeAxisShaperParams:
    def __init__(self, shaper_type='mzv', shaper_freq=0.0):
        self.shaper_type = shaper_type
        self.shaper_freq = shaper_freq


class FakeAxisShaper:
    def __init__(self, axis, shaper_type='mzv', shaper_freq=0.0):
        self.axis = axis
        self.params = FakeAxisShaperParams(shaper_type, shaper_freq)


class FakeInputShaper:
    """Stands in for the real registered 'input_shaper' object. Its own
    x/y AxisInputShaper-alikes start with shaper_freq=0.0 (upstream's own
    real default when nothing has ever been calibrated) - a test's fake
    SHAPER_CALIBRATE handler mutates .params in place, exactly like real
    ShaperCalibrate.apply_params()'s SET_INPUT_SHAPER call does."""

    def __init__(self):
        self.x = FakeAxisShaper('x')
        self.y = FakeAxisShaper('y')
        self.z = FakeAxisShaper('z')

    def get_shapers(self):
        return [self.x, self.y, self.z]


def _build_input_shaper_calibrate(
        config_overrides=None, shaper_calibrate_ok=True,
        result_x=('mzv', 45.3), result_y=('ei', 38.7),
        include_resonance_tester=True, include_input_shaper=True):
    printer = fake.FakePrinter()
    gcode = DispatchingFakeGCode()
    printer.add_object('gcode', gcode)
    printer.add_object('probe', FakeProbeObj())
    printer.add_object('configfile', FakeConfigFile())
    if include_resonance_tester:
        printer.add_object('resonance_tester', object())
    input_shaper_obj = FakeInputShaper()
    if include_input_shaper:
        printer.add_object('input_shaper', input_shaper_obj)

    def fake_shaper_calibrate(gcmd):
        if not shaper_calibrate_ok:
            raise fake.CommandError("SHAPER_CALIBRATE: simulated failure")
        axis = (gcmd.get('AXIS', '') or '').upper()
        if axis == 'X':
            input_shaper_obj.x.params.shaper_type = result_x[0]
            input_shaper_obj.x.params.shaper_freq = result_x[1]
        elif axis == 'Y':
            input_shaper_obj.y.params.shaper_type = result_y[0]
            input_shaper_obj.y.params.shaper_freq = result_y[1]
    gcode.commands['SHAPER_CALIBRATE'] = fake_shaper_calibrate

    values = dict(config_overrides or {})
    _isolate_history(values)
    values.setdefault('reference_x', '20')
    values.setdefault('reference_y', '25')
    config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
    coordinator = nebulaos_calibration.NebulaOSCalibration(config)
    config.assert_all_consumed()
    return printer, gcode, coordinator, input_shaper_obj


class InputShaperCalibrateTest(unittest.TestCase):
    """NEBULAOS_INPUT_SHAPER_CALIBRATE's real, 3-call guided workflow for
    a MOVABLE clip-on accelerometer (corrected live 2026-09-03 - the
    operator confirmed the sensor is not fixed-mounted, contradicting an
    earlier draft's assumption): plain call (home) -> CONTINUE=1 (measure
    X, ask for the bed move) -> CONTINUE=1 (measure Y, commit)."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'input_shaper_journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _build(self, **kwargs):
        overrides = {'input_shaper_journal_path': self.journal_path}
        overrides.update(kwargs.pop('config_overrides', None) or {})
        return _build_input_shaper_calibrate(
            config_overrides=overrides, **kwargs)

    def test_first_call_homes_and_asks_for_toolhead_mount(self):
        printer, gcode, coord, _ = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, ['G28'])
        self.assertEqual(coord.input_shaper_state, 'awaiting_x_mount')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['stage'], 'home')

    def test_second_call_measures_x_and_asks_for_bed_move(self):
        printer, gcode, coord, _ = self._build(result_x=('mzv', 45.3))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run, ['G28', 'SHAPER_CALIBRATE AXIS=X'])
        self.assertEqual(coord.input_shaper_state, 'awaiting_y_mount')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['stage'], 'measure_x')

    def test_third_call_measures_y_and_commits(self):
        printer, gcode, coord, _ = self._build(
            result_x=('mzv', 45.3), result_y=('ei', 38.7))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(RestartTriggered):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run,
                          ['G28', 'SHAPER_CALIBRATE AXIS=X',
                           'SHAPER_CALIBRATE AXIS=Y', 'SAVE_CONFIG'])
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(
            journal['state'], calibration_journal.STATE_COMMIT_REQUESTED)
        self.assertEqual(journal['expected_values'], {
            'input_shaper.shaper_type_x': 'mzv',
            'input_shaper.shaper_freq_x': 45.3,
            'input_shaper.shaper_type_y': 'ei',
            'input_shaper.shaper_freq_y': 38.7,
        })
        self.assertEqual(coord.input_shaper_stage, 'commit')

    def test_continue_without_a_start_is_rejected(self):
        printer, gcode, coord, _ = self._build()
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run, [])

    def test_missing_resonance_tester_raises_before_any_motion(self):
        printer, gcode, coord, _ = self._build(include_resonance_tester=False)
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, [])
        self.assertEqual(coord.input_shaper_state, 'error')

    def test_missing_input_shaper_object_raises_before_any_motion(self):
        printer, gcode, coord, _ = self._build(include_input_shaper=False)
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, [])

    def test_zero_freq_result_on_x_is_rejected_before_asking_for_bed_move(self):
        printer, gcode, coord, _ = self._build(result_x=('mzv', 0.0))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.input_shaper_state, 'error')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)

    def test_zero_freq_result_on_y_is_rejected_before_commit(self):
        printer, gcode, coord, _ = self._build(result_y=('mzv', 0.0))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertNotIn('SAVE_CONFIG', gcode.scripts_run)
        self.assertEqual(coord.input_shaper_state, 'error')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)

    def test_shaper_calibrate_failure_on_x_never_asks_for_bed_move(self):
        printer, gcode, coord, _ = self._build(shaper_calibrate_ok=False)
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run, ['G28', 'SHAPER_CALIBRATE AXIS=X'])
        self.assertEqual(coord.input_shaper_state, 'error')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)

    def test_cannot_start_second_run_while_awaiting_a_sensor_move(self):
        printer, gcode, coord, _ = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, ['G28'])

    def test_can_start_a_new_run_after_a_real_restart(self):
        # A real restart replaces the whole process - the in-memory
        # input_shaper_state on the OLD coordinator instance staying at
        # whatever it was mid-flight (here 'awaiting_y_mount', since
        # nothing along the commit/SAVE_CONFIG path updates it further -
        # matching cmd_auto_calibrate's own identical behavior) is
        # correct and expected, not a bug: __init__ on the NEW instance
        # naturally resets to 'idle', which is what makes a next run
        # startable, not calling the old instance again.
        printer, gcode, coord, _ = self._build(
            result_x=('mzv', 45.3), result_y=('ei', 38.7))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(RestartTriggered):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.input_shaper_state, 'awaiting_y_mount')

        fresh_printer, fresh_gcode, fresh_coord, _ = self._build(
            result_x=('mzv', 45.3), result_y=('ei', 38.7))
        self.assertEqual(fresh_coord.input_shaper_state, 'idle')
        fresh_coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(fresh_gcode.scripts_run, ['G28'])
        self.assertEqual(fresh_coord.input_shaper_state, 'awaiting_x_mount')

    def test_status_fields_present_and_idle_by_default(self):
        printer, gcode, coord, _ = self._build()
        status = coord.get_status(0.0)
        self.assertEqual(status['input_shaper_state'], 'idle')
        self.assertIsNone(status['input_shaper_stage'])
        self.assertIsNone(status['input_shaper_error'])
        self.assertIsNone(status['input_shaper_result'])


class InputShaperExplicitParamsTest(unittest.TestCase):
    """Mission Phase 2, overnight 2026-09-03/04 prep: this guided workflow
    must be able to own its own explicit FREQ_END=/ACCEL_PER_HZ= instead
    of accidentally depending on whatever [resonance_tester] itself
    happens to default to - proves the EXACT upstream command string
    generated in both the unset (unchanged, live-proven-safe) case and
    the explicit-parameters case. No resonance/shaper analysis is
    duplicated here - only command-string generation is tested."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'input_shaper_journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _build(self, shaper_freq_end=None, shaper_accel_per_hz=None, **kwargs):
        overrides = {'input_shaper_journal_path': self.journal_path}
        if shaper_freq_end is not None:
            overrides['shaper_freq_end'] = shaper_freq_end
        if shaper_accel_per_hz is not None:
            overrides['shaper_accel_per_hz'] = shaper_accel_per_hz
        overrides.update(kwargs.pop('config_overrides', None) or {})
        return _build_input_shaper_calibrate(config_overrides=overrides, **kwargs)

    def test_default_unset_produces_the_exact_bare_command(self):
        # Byte-for-byte the same command this workflow has always sent -
        # proves the new options are a pure no-op when left unconfigured.
        printer, gcode, coord, _ = self._build()
        self.assertEqual(
            coord._build_shaper_calibrate_script('x'), 'SHAPER_CALIBRATE AXIS=X')
        self.assertEqual(
            coord._build_shaper_calibrate_script('y'), 'SHAPER_CALIBRATE AXIS=Y')

    def test_freq_end_only(self):
        printer, gcode, coord, _ = self._build(shaper_freq_end='80')
        self.assertEqual(
            coord._build_shaper_calibrate_script('x'),
            'SHAPER_CALIBRATE AXIS=X FREQ_END=80.0')

    def test_accel_per_hz_only(self):
        printer, gcode, coord, _ = self._build(shaper_accel_per_hz='50')
        self.assertEqual(
            coord._build_shaper_calibrate_script('x'),
            'SHAPER_CALIBRATE AXIS=X ACCEL_PER_HZ=50.0')

    def test_both_params_together_x_and_y(self):
        printer, gcode, coord, _ = self._build(
            shaper_freq_end='80', shaper_accel_per_hz='50')
        self.assertEqual(
            coord._build_shaper_calibrate_script('x'),
            'SHAPER_CALIBRATE AXIS=X FREQ_END=80.0 ACCEL_PER_HZ=50.0')
        self.assertEqual(
            coord._build_shaper_calibrate_script('y'),
            'SHAPER_CALIBRATE AXIS=Y FREQ_END=80.0 ACCEL_PER_HZ=50.0')

    def test_full_guided_run_sends_the_explicit_command_for_both_axes(self):
        # End-to-end: the actual gcode scripts run_script_from_command
        # receives during a real 3-call guided sequence, not just the
        # builder in isolation.
        printer, gcode, coord, _ = self._build(
            shaper_freq_end='80', shaper_accel_per_hz='50',
            result_x=('mzv', 55.1), result_y=('mzv', 34.9))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(RestartTriggered):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run, [
            'G28',
            'SHAPER_CALIBRATE AXIS=X FREQ_END=80.0 ACCEL_PER_HZ=50.0',
            'SHAPER_CALIBRATE AXIS=Y FREQ_END=80.0 ACCEL_PER_HZ=50.0',
            'SAVE_CONFIG',
        ])

    def test_config_values_are_not_silently_reused_as_defaults_elsewhere(self):
        # shaper_freq_end/shaper_accel_per_hz must only ever affect the
        # command this workflow itself builds - never [resonance_tester]'s
        # own config, which this module never touches.
        printer, gcode, coord, _ = self._build(
            shaper_freq_end='80', shaper_accel_per_hz='50')
        self.assertFalse(hasattr(coord, 'max_freq'))
        self.assertFalse(hasattr(coord, 'accel_per_hz'))


class InputShaperPostRestartVerificationTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'input_shaper_journal.json')

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _write_pending_journal(self, expected_values):
        j = calibration_journal.new_journal(1, 'input_shaper_calibrate', now=0.0)
        calibration_journal.mark_commit_requested(j, expected_values, now=1.0)
        calibration_journal.write_journal(j, path=self.journal_path)
        return j

    def test_matching_shaper_params_after_restart_marks_complete(self):
        self._write_pending_journal({
            'input_shaper.shaper_type_x': 'mzv',
            'input_shaper.shaper_freq_x': 45.3,
            'input_shaper.shaper_type_y': 'ei',
            'input_shaper.shaper_freq_y': 38.7,
        })
        printer, gcode, coord, input_shaper_obj = _build_input_shaper_calibrate(
            config_overrides={'input_shaper_journal_path': self.journal_path})
        input_shaper_obj.x.params.shaper_type = 'mzv'
        input_shaper_obj.x.params.shaper_freq = 45.3
        input_shaper_obj.y.params.shaper_type = 'ei'
        input_shaper_obj.y.params.shaper_freq = 38.7
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_COMPLETE)
        self.assertEqual(coord.input_shaper_state, calibration_journal.STATE_COMPLETE)

    def test_mismatched_shaper_freq_after_restart_marks_error(self):
        self._write_pending_journal({
            'input_shaper.shaper_type_x': 'mzv',
            'input_shaper.shaper_freq_x': 45.3,
        })
        printer, gcode, coord, input_shaper_obj = _build_input_shaper_calibrate(
            config_overrides={'input_shaper_journal_path': self.journal_path})
        input_shaper_obj.x.params.shaper_type = 'mzv'
        input_shaper_obj.x.params.shaper_freq = 12.0
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertIn('shaper_freq_x', journal['error'])

    def test_missing_input_shaper_object_after_restart_marks_error(self):
        self._write_pending_journal({'input_shaper.shaper_type_x': 'mzv'})
        printer, gcode, coord, _ = _build_input_shaper_calibrate(
            config_overrides={'input_shaper_journal_path': self.journal_path},
            include_input_shaper=False)
        printer.send_event('klippy:ready')
        journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)

    def test_auto_calibrate_and_input_shaper_journals_are_independent(self):
        # A pending auto_calibrate journal at the DEFAULT journal_path must
        # not be disturbed by input-shaper verification, and vice versa -
        # they are two separate files by design (see input_shaper_journal_
        # path's own __init__ comment).
        # 1.795 matches FakeProbeObj()'s own default z_offset - _build_
        # input_shaper_calibrate() below has no probe_obj= parameter, so
        # this test uses that same default rather than introducing one.
        auto_journal_path = os.path.join(self.tmpdir, 'auto_journal.json')
        aj = calibration_journal.new_journal(1, 'auto_calibrate', now=0.0)
        calibration_journal.mark_commit_requested(
            aj, {'bltouch.z_offset': 1.795, 'bed_mesh.profile': 'default'},
            now=1.0)
        calibration_journal.write_journal(aj, path=auto_journal_path)
        self._write_pending_journal({
            'input_shaper.shaper_type_x': 'mzv',
            'input_shaper.shaper_freq_x': 45.3,
        })
        printer, gcode, coord, input_shaper_obj = _build_input_shaper_calibrate(
            config_overrides={
                'input_shaper_journal_path': self.journal_path,
                'journal_path': auto_journal_path,
            })
        printer.add_object('bed_mesh', FakeBedMesh(profile_name='default'))
        input_shaper_obj.x.params.shaper_type = 'mzv'
        input_shaper_obj.x.params.shaper_freq = 45.3
        printer.send_event('klippy:ready')
        auto_journal = calibration_journal.read_journal(path=auto_journal_path)
        input_shaper_journal = calibration_journal.read_journal(path=self.journal_path)
        self.assertEqual(auto_journal['state'], calibration_journal.STATE_COMPLETE)
        self.assertEqual(input_shaper_journal['state'], calibration_journal.STATE_COMPLETE)
        self.assertEqual(coord.auto_calibrate_state, calibration_journal.STATE_COMPLETE)
        self.assertEqual(coord.input_shaper_state, calibration_journal.STATE_COMPLETE)


# ----------------------------------------------------------------------
# NEBULAOS_ESTEPS_CALIBRATE (mission §14)
# ----------------------------------------------------------------------
class FakeStepper:
    def __init__(self, rotation_distance):
        self._rotation_distance = rotation_distance

    def get_rotation_distance(self):
        return (self._rotation_distance, 200)


class FakeExtruderStepper:
    def __init__(self, rotation_distance):
        self.stepper = FakeStepper(rotation_distance)


class FakeExtruderObj:
    """Stands in for the real registered extruder object
    (kinematics/extruder.py's PrinterExtruder) - models only
    extruder_stepper.stepper.get_rotation_distance(), the one real seam
    nebulaos_calibration.py's E-Steps workflow reads directly (matching
    upstream's own SET_EXTRUDER_ROTATION_DISTANCE, which reads/writes the
    exact same attribute)."""

    def __init__(self, rotation_distance=7.5, has_stepper=True):
        self.extruder_stepper = (
            FakeExtruderStepper(rotation_distance) if has_stepper else None)


def _build_esteps(extruder_obj=None, config_overrides=None):
    printer, gcode, coord = _build(config_overrides=config_overrides)
    printer.add_object(
        'extruder', extruder_obj if extruder_obj is not None else FakeExtruderObj())
    return printer, gcode, coord


class EStepsStartTest(unittest.TestCase):
    def test_happy_path_heats_and_waits_for_continue(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'awaiting_continue')
        self.assertEqual(coord.esteps_id, 1)
        self.assertEqual(coord.esteps_extruder_name, 'extruder')
        self.assertEqual(gcode.scripts_run, ['M104 S200.0', 'M109 S200.0'])

    def test_missing_extruder_object_rejected(self):
        printer, gcode, coord = _build()  # no 'extruder' object added
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'idle')

    def test_extruder_without_rotation_distance_stepper_rejected(self):
        printer, gcode, coord = _build_esteps(
            FakeExtruderObj(has_stepper=False))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({}))

    def test_cannot_start_a_second_run_while_awaiting_continue(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({}))

    def test_cannot_start_a_second_run_while_awaiting_measurement(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({}))

    def test_custom_temp_is_honored(self):
        printer, gcode, coord = _build_esteps(
            config_overrides={'esteps_temp': '215'})
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, ['M104 S215.0', 'M109 S215.0'])

    def test_explicit_extruder_param_is_used_and_recorded(self):
        printer, gcode, coord = _build(config_overrides=None)
        printer.add_object('extruder1', FakeExtruderObj())
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'EXTRUDER': 'extruder1'}))
        self.assertEqual(coord.esteps_extruder_name, 'extruder1')


class EStepsExtrudeTest(unittest.TestCase):
    def _started(self, extruder_obj=None, config_overrides=None):
        printer, gcode, coord = _build_esteps(extruder_obj, config_overrides)
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        gcode.scripts_run = []  # isolate CONTINUE=1's own scripts
        return printer, gcode, coord

    def test_continue_without_start_is_rejected(self):
        printer, gcode, coord = _build_esteps()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))

    def test_continue_extrudes_exactly_the_commanded_length(self):
        printer, gcode, coord = self._started()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.esteps_state, 'awaiting_measurement')
        self.assertEqual(gcode.scripts_run,
                          ['M82', 'G92 E0', 'G1 E100.0000 F300'])
        self.assertEqual(coord.esteps_commanded_length, 100.)

    def test_measurement_prompt_can_be_closed_for_on_screen_entry(self):
        # D3: GuppyScreen's E-Steps panel takes the measurement itself; the
        # prompt must offer a button that only closes the dialog.
        printer, gcode, coord = self._started()
        raw = []
        gcode.respond_raw = raw.append
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertIn('// action:prompt_button Enter measurement|'
                      'RESPOND TYPE=command MSG=action:prompt_end', raw)
        self.assertIn('// action:prompt_button Cancel|_NEBULAOS_ESTEPS_CANCEL', raw)
        self.assertEqual(coord.esteps_state, 'awaiting_measurement')

    def test_records_old_rotation_distance_before_extruding(self):
        printer, gcode, coord = self._started(FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertAlmostEqual(coord.esteps_old_rotation_distance, 7.5, places=9)

    def test_custom_commanded_length_and_speed_are_honored(self):
        printer, gcode, coord = self._started(
            config_overrides={'esteps_commanded_length_mm': '50',
                               'esteps_extrude_speed_mm_s': '2'})
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.scripts_run,
                          ['M82', 'G92 E0', 'G1 E50.0000 F120'])

    def test_cannot_continue_twice(self):
        printer, gcode, coord = self._started()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))


class EStepsApplyTest(unittest.TestCase):
    def _awaiting_measurement(self, extruder_obj=None, config_overrides=None):
        printer, gcode, coord = _build_esteps(extruder_obj, config_overrides)
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        gcode.scripts_run = []  # isolate MEASURED='s own scripts
        return printer, gcode, coord

    def test_measured_without_continue_is_rejected(self):
        printer, gcode, coord = _build_esteps()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '100'}))

    def test_exact_measurement_leaves_rotation_distance_unchanged(self):
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '100'}))
        self.assertEqual(coord.esteps_state, 'awaiting_confirmation')
        self.assertAlmostEqual(coord.esteps_new_rotation_distance, 7.5, places=9)
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'complete')
        self.assertIn('SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder '
                       'DISTANCE=7.500000', gcode.scripts_run)

    def test_under_extrusion_formula_matches_upstream_measure_and_trim(self):
        # Upstream's own documented relationship:
        # new = old * actual / commanded. 95mm actually came out of a
        # commanded 100mm -> rotation_distance must SHRINK proportionally.
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        self.assertAlmostEqual(
            coord.esteps_new_rotation_distance, 7.5 * 95. / 100., places=9)

    def test_over_extrusion_grows_rotation_distance(self):
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '108'}))
        self.assertAlmostEqual(
            coord.esteps_new_rotation_distance, 7.5 * 108. / 100., places=9)

    def test_result_is_staged_for_save_config(self):
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        self.assertEqual(coord.esteps_state, 'awaiting_confirmation')
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'complete')
        self.assertEqual(len(configfile.set_calls), 1)
        section, option, value = configfile.set_calls[0]
        self.assertEqual(section, 'extruder')
        self.assertEqual(option, 'rotation_distance')
        self.assertAlmostEqual(float(value), 7.5 * 95. / 100., places=5)

    def test_implausible_correction_is_rejected_and_not_applied(self):
        # 50mm measured vs 100mm commanded is a 50% implied correction -
        # exceeds the default 30% sanity ceiling.
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5))
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '50'}))
        self.assertIn('esteps_max_correction_ratio', str(ctx.exception))
        self.assertEqual(coord.esteps_state, 'error')
        self.assertEqual(gcode.scripts_run, [])
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])

    def test_custom_max_correction_ratio_is_honored(self):
        printer, gcode, coord = self._awaiting_measurement(
            FakeExtruderObj(rotation_distance=7.5),
            config_overrides={'esteps_max_correction_ratio': '0.6'})
        # 50% correction now passes under a 60% ceiling.
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '50'}))
        self.assertEqual(coord.esteps_state, 'awaiting_confirmation')
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'complete')

    def test_zero_measured_is_rejected(self):
        printer, gcode, coord = self._awaiting_measurement()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '0'}))

    def test_negative_measured_is_rejected(self):
        printer, gcode, coord = self._awaiting_measurement()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '-5'}))

    def test_cannot_apply_twice(self):
        printer, gcode, coord = self._awaiting_measurement()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '100'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '100'}))

    def test_can_start_a_new_run_after_completion(self):
        printer, gcode, coord = self._awaiting_measurement()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '100'}))
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))  # must not raise
        self.assertEqual(coord.esteps_state, 'awaiting_continue')
        self.assertEqual(coord.esteps_id, 2)


class EStepsStatusTest(unittest.TestCase):
    def test_status_fields_present_and_idle_by_default(self):
        printer, gcode, coord = _build_esteps()
        status = coord.get_status(0.)
        self.assertEqual(status['esteps_state'], 'idle')
        self.assertEqual(status['esteps_id'], 0)
        self.assertIsNone(status['esteps_error'])
        self.assertIsNone(status['esteps_commanded_length'])
        self.assertIsNone(status['esteps_measured_length'])
        self.assertIsNone(status['esteps_old_rotation_distance'])
        self.assertIsNone(status['esteps_new_rotation_distance'])

    def test_status_reflects_completed_run(self):
        printer, gcode, coord = _build_esteps(FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        status = coord.get_status(0.)
        self.assertEqual(status['esteps_state'], 'awaiting_confirmation')
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        status = coord.get_status(0.)
        self.assertEqual(status['esteps_state'], 'complete')
        self.assertEqual(status['esteps_commanded_length'], 100.)
        self.assertEqual(status['esteps_measured_length'], 95.)
        self.assertAlmostEqual(status['esteps_old_rotation_distance'], 7.5, places=9)
        self.assertAlmostEqual(
            status['esteps_new_rotation_distance'], 7.5 * 95. / 100., places=9)


class EStepsCancelTest(unittest.TestCase):
    def test_cancel_from_awaiting_continue_resets_to_idle(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'awaiting_continue')
        coord.cmd_esteps_cancel(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'cancelled')

    def test_cancel_from_awaiting_measurement_preserves_original_rd(self):
        printer, gcode, coord = _build_esteps(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.esteps_state, 'awaiting_measurement')
        coord.cmd_esteps_cancel(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'cancelled')
        self.assertNotIn('SET_EXTRUDER_ROTATION_DISTANCE', ''.join(gcode.scripts_run))

    def test_cancel_from_awaiting_confirmation_preserves_original_rd(self):
        printer, gcode, coord = _build_esteps(
            FakeExtruderObj(rotation_distance=7.5))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        self.assertEqual(coord.esteps_state, 'awaiting_confirmation')
        gcode.scripts_run = []
        coord.cmd_esteps_cancel(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'cancelled')
        configfile = printer.lookup_object('configfile')
        self.assertEqual(configfile.set_calls, [])

    def test_cancel_when_idle_is_rejected(self):
        printer, gcode, coord = _build_esteps()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_cancel(fake.FakeGCmd({}))

    def test_can_start_new_run_after_cancel(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_cancel(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'awaiting_continue')
        self.assertEqual(coord.esteps_id, 2)


class EStepsConfirmTest(unittest.TestCase):
    def _awaiting_confirmation(self, rd=7.5):
        printer, gcode, coord = _build_esteps(
            FakeExtruderObj(rotation_distance=rd))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        gcode.scripts_run = []
        return printer, gcode, coord

    def test_confirm_applies_and_persists(self):
        printer, gcode, coord = self._awaiting_confirmation()
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        self.assertEqual(coord.esteps_state, 'complete')
        set_rd = [s for s in gcode.scripts_run
                  if 'SET_EXTRUDER_ROTATION_DISTANCE' in s]
        self.assertEqual(len(set_rd), 1)
        configfile = printer.lookup_object('configfile')
        self.assertEqual(len(configfile.set_calls), 1)
        save_cmds = [s for s in gcode.scripts_run if s == 'SAVE_CONFIG']
        self.assertEqual(len(save_cmds), 1)

    def test_confirm_when_not_awaiting_confirmation_is_rejected(self):
        printer, gcode, coord = _build_esteps()
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_confirm(fake.FakeGCmd({}))

    def test_confirm_when_awaiting_measurement_is_rejected(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_confirm(fake.FakeGCmd({}))


# ----------------------------------------------------------------------
# G83a (Run 13): load-cell guard popup. The guided calibration itself is
# tested in test_nebulaos_load_cell_calibration.py (G86).
# ----------------------------------------------------------------------
class FakeLoadCell:
    """Upstream LoadCell's public calibration API, with scripted readings."""
    def __init__(self, readings, calibrated=False, counts_per_gram=None):
        self.readings = list(readings)
        self.calibrated = calibrated
        self.counts_per_gram = counts_per_gram
        self.set_calls = []
        self.tare_calls = []

    def avg_counts(self):
        return self.readings.pop(0)

    def saturation_range(self):
        return -0x800000, 0x7FFFFF

    def counts_to_percent(self, counts):
        return counts / 0x7FFFFF * 100.

    def is_calibrated(self):
        return self.calibrated

    def get_counts_per_gram(self):
        return self.counts_per_gram

    def set_calibration(self, cpg, tare):
        self.set_calls.append((cpg, tare))

    def tare(self, counts):
        self.tare_calls.append(counts)


class FakeLoadCellProbe(FakeZOffsetProbe):
    def __init__(self, load_cell):
        super().__init__(is_calibrated=load_cell.calibrated)
        self.load_cell = load_cell

    def get_load_cell(self):
        return self.load_cell


class FakePrintStats:
    def __init__(self, state='standby'):
        self.state = state

    def get_status(self, eventtime):
        return {'state': self.state}


def _build_load_cell(readings, print_state='standby', **kw):
    lc = FakeLoadCell(readings, **kw)
    printer, gcode, coord = _build(z_offset_probe=FakeLoadCellProbe(lc),
                                   z_compensate=FakeZCompensate(20., 25.))
    printer.add_object('print_stats', FakePrintStats(print_state))
    prompts = []
    coord._send_action_prompt = lambda title, lines, buttons=None: \
        prompts.append((title, list(lines), list(buttons or [])))
    return printer, gcode, coord, lc, prompts


class LoadCellGuardTest(unittest.TestCase):
    def test_z_offset_refuses_and_offers_calibration(self):
        printer, gcode, coord, lc, prompts = _build_load_cell([])
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertIn('NEBULAOS_LOAD_CELL_CALIBRATE', str(ctx.exception))
        self.assertEqual(prompts[-1][0], 'Load cell not calibrated')
        self.assertIn(('Calibrate load cell', 'NEBULAOS_LOAD_CELL_CALIBRATE'),
                      prompts[-1][2])

    def test_calibrated_cell_gets_no_popup(self):
        printer, gcode, coord, lc, prompts = _build_load_cell(
            [], calibrated=True, counts_per_gram=85.7)
        coord._offer_load_cell_calibration()   # direct call still works
        prompts.clear()
        self.assertTrue(coord.get_status(0.)['load_cell_calibrated'])


# ----------------------------------------------------------------------
# G83b-auto (Run 14): NEBULAOS_RAW_CONTACT_COMPARE - supervised stage C
# ----------------------------------------------------------------------
from . import nebulaos_raw_contact as raw_contact


class FakeCompareProbe(FakeZOffsetProbe):
    """A calibrated ke-dev-like probe exposing the plan_arming contract."""
    def __init__(self, calibrated=True, cpg=94.9):
        super().__init__(is_calibrated=calibrated)
        self.cpg = cpg
        self.plans = []
        sensor = type('S', (), {'get_samples_per_second': lambda s: 80.})()
        self.lc = type('LC', (), {
            'get_counts_per_gram': lambda s: cpg,
            'get_sensor': lambda s: sensor})()

    def get_load_cell(self):
        return self.lc

    def plan_arming(self, caller, profile=None):
        self.plans.append((caller, profile))
        if profile is not None:
            return raw_contact.ARM_RAW, profile
        return raw_contact.ARM_CALIBRATED, None

    def get_status(self, eventtime):
        return {'is_calibrated': self._is_calibrated, 'trigger_force': 75.,
                'force_safety_limit': 2000.,
                'effective_contact_mode': 'calibrated_force',
                'last_peak_force_g': -200., 'last_force_at_trigger_g': -80.,
                'last_raw_peak_delta_counts': -19000}


class _Toolhead:
    def __init__(self, homed='xyz'):
        self.homed = homed

    def get_status(self, eventtime):
        return {'homed_axes': self.homed}


class _Stats:
    def __init__(self, state):
        self.state = state

    def get_status(self, eventtime):
        return {'state': self.state}


class RawContactCompareTest(unittest.TestCase):
    PARAMS = {'SUPERVISED': '1', 'TRIGGER_COUNTS': '6400', 'POLARITY': '-1'}

    def _build(self, probe=None, homed='xyz', print_state='standby'):
        probe = probe or FakeCompareProbe()
        printer, gcode, coord = _build(probe, FakeProbeObj(),
                                       FakeZCompensate(20., 25.))
        printer.add_object('toolhead', _Toolhead(homed))
        printer.add_object('print_stats', _Stats(print_state))
        self.calls = []

        def fake_measure(*args, **kw):
            self.calls.append(kw)
            return _accepted_measurement(20., 25., 2.5, 0.831)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            fake_measure
        self.addCleanup(setattr, nebulaos_calibration.nebulaos_probe_pair,
                        'measure_probe_nozzle_pair', orig)
        return printer, gcode, coord, probe

    def _run(self, coord, **over):
        params = dict(self.PARAMS)
        params.update({k: str(v) for k, v in over.items()})
        params = {k: v for k, v in params.items() if v != 'None'}
        coord.cmd_raw_contact_compare(fake.FakeGCmd(params))

    def test_calibrated_then_raw_candidate_nothing_saved(self):
        printer, gcode, coord, probe = self._build()
        self._run(coord)
        self.assertEqual(len(self.calls), 2)
        # G99: the calibrated half is armed explicitly (a touch without a
        # plan would follow the user's mode, automatic by default)
        self.assertEqual(self.calls[0]['arming'],
                         (raw_contact.ARM_CALIBRATED, None))
        kind, profile = self.calls[1]['arming']
        self.assertEqual(kind, raw_contact.ARM_RAW)
        self.assertEqual(profile['trigger_counts'], 6400)
        self.assertEqual(profile['polarity'], -1)
        self.assertEqual(self.calls[1]['pro_cnt'], 3)
        self.assertEqual(coord.raw_compare_state, 'complete')
        self.assertAlmostEqual(coord.raw_compare_result['z_offset_difference'],
                               0.0)
        self.assertNotIn('SAVE_CONFIG', gcode.scripts_run)
        self.assertEqual(printer.lookup_object('configfile').set_calls, [])

    def test_needs_supervised(self):
        printer, gcode, coord, probe = self._build()
        with self.assertRaises(fake.CommandError):
            self._run(coord, SUPERVISED=None)
        self.assertEqual(self.calls, [])

    def test_fixed_reference_point_only(self):
        printer, gcode, coord, probe = self._build()
        with self.assertRaises(fake.CommandError):
            self._run(coord, X=100)
        self.assertEqual(self.calls, [])

    def test_sample_count_is_capped(self):
        printer, gcode, coord, probe = self._build()
        with self.assertRaises(fake.CommandError):
            self._run(coord, SAMPLES=6)

    def test_refused_unhomed_printing_or_uncalibrated(self):
        for kw in ({'homed': ''}, {'print_state': 'printing'},
                   {'probe': FakeCompareProbe(calibrated=False)}):
            printer, gcode, coord, probe = self._build(**kw)
            with self.assertRaises(fake.CommandError):
                self._run(coord)
            self.assertEqual(self.calls, [])

    def test_candidate_above_the_calibrated_trigger_force_is_refused(self):
        printer, gcode, coord, probe = self._build()
        with self.assertRaises(fake.CommandError) as ctx:
            self._run(coord, TRIGGER_COUNTS=9500)       # 100 g on 94.9 c/g
        self.assertIn('above trigger_force', str(ctx.exception))
        self.assertEqual(self.calls, [])

    def test_z_offset_inside_auto_calibrate_is_its_own_caller(self):
        printer, gcode, coord, probe = self._build()
        coord.auto_calibrate_state = 'running'
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.plans[0][0], raw_contact.CALLER_AUTO_CALIBRATE)
        # G99: the caller no longer decides - an unknown profile still never
        # resolves to raw, whoever asks
        self.assertEqual(raw_contact.resolve_arming(
            'raw_contact', raw_contact.CALLER_AUTO_CALIBRATE, False, 'x', 0)[0],
            None)

    def test_normal_z_offset_uses_the_probe_plan_for_the_pair_caller(self):
        printer, gcode, coord, probe = self._build()
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.plans[0],
                         (raw_contact.CALLER_Z_OFFSET_PAIR, None))
        self.assertEqual(self.calls[0]['arming'],
                         (raw_contact.ARM_CALIBRATED, None))


# ----------------------------------------------------------------------
# G99 (2026-10-22): automatic load-cell contact is the default. The
# coordinator follows the probe's mode: automatic runs the no-motion check
# first and arms raw; manual needs the bottle calibration (as before).
# ----------------------------------------------------------------------
class FakeModeProbe(FakeZOffsetProbe):
    """The probe's G99 surface, with the real resolve_arming() rule."""
    def __init__(self, mode='auto', calibrated=False, check_ok=True,
                 reference=None):
        super().__init__(is_calibrated=calibrated)
        self.mode = mode
        self.check_ok = check_ok
        self.reference = reference
        self.failed = False
        self.checks = 0
        self.plans = []

    def load_cell_mode(self):
        return self.mode

    def run_auto_check(self):
        self.checks += 1
        ok = self.check_ok
        if isinstance(ok, list):            # one result per check, in order
            ok = ok.pop(0)
        if ok:
            self.reference, self.failed = -240426, False
            return True, ''
        self.reference, self.failed = None, True
        return False, 'the sensor reading does not change at all'

    def plan_arming(self, caller, profile=None):
        self.plans.append(caller)
        return raw_contact.resolve_arming(
            self.mode, caller, self._is_calibrated,
            raw_contact.DEFAULT_PROFILE_ID, self.reference,
            auto_check_failed=self.failed)

    def contact_ready(self, caller):
        return self.plan_arming(caller)[0] is not None


class LoadCellModeTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        self.calls = []

        def fake_measure(*args, **kw):
            self.calls.append(kw)
            return _accepted_measurement(20., 25., 2.5, 0.831)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            fake_measure
        self.addCleanup(setattr, nebulaos_calibration.nebulaos_probe_pair,
                        'measure_probe_nozzle_pair', orig)

    def _z_offset(self, probe):
        printer, gcode, coord = _build(probe, FakeProbeObj(),
                                       FakeZCompensate(20., 25.))
        self.prompts = []
        coord._send_action_prompt = lambda title, lines, buttons=None: \
            self.prompts.append((title, list(lines), list(buttons or [])))
        return printer, gcode, coord

    def _auto(self, probe):
        printer, gcode, coord = _build_auto_calibrate(
            probe, FakeProbeObj(z_offset=1.795),
            config_overrides={'journal_path':
                              os.path.join(self.tmpdir, 'journal.json')})
        self.prompts = []
        coord._send_action_prompt = lambda title, lines, buttons=None: \
            self.prompts.append((title, list(lines), list(buttons or [])))
        self.cleans = []
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = self.cleans.append
        gcode.commands['_NEBULAOS_Z_OFFSET_CALIBRATE'] = \
            coord.cmd_z_offset_calibrate
        return printer, gcode, coord

    # --- standalone Z-offset ------------------------------------------
    def test_z_offset_auto_runs_the_check_then_touches_raw(self):
        probe = FakeModeProbe('auto')        # no bottle calibration needed
        printer, gcode, coord = self._z_offset(probe)
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 1)
        kind, profile = self.calls[0]['arming']
        self.assertEqual(kind, raw_contact.ARM_RAW)
        self.assertEqual((profile['id'], profile['trigger_counts'],
                          profile['polarity']), ('ke-stock-v1', 6400, -1))
        self.assertEqual(coord.z_offset_state, 'complete')
        self.assertEqual(gcode.scripts_run[-1], 'SAVE_CONFIG')

    def test_z_offset_auto_check_failure_stops_before_motion(self):
        probe = FakeModeProbe('auto', check_ok=False)
        printer, gcode, coord = self._z_offset(probe)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertIn('does not change', str(ctx.exception))
        self.assertIn('Manual', str(ctx.exception))
        self.assertEqual(self.calls, [])
        self.assertEqual(self.prompts[-1][0], 'Automatic load cell check failed')
        self.assertIn(('Manual calibration', 'NEBULAOS_LOAD_CELL_CALIBRATE'),
                      self.prompts[-1][2])
        self.assertNotIn('SAVE_CONFIG', gcode.scripts_run)

    def test_z_offset_manual_uses_the_calibration_without_a_check(self):
        probe = FakeModeProbe('manual', calibrated=True)
        printer, gcode, coord = self._z_offset(probe)
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 0)
        self.assertEqual(self.calls[0]['arming'],
                         (raw_contact.ARM_CALIBRATED, None))

    def test_z_offset_manual_without_bottle_calibration_refuses(self):
        probe = FakeModeProbe('manual', calibrated=False, reference=-240426)
        printer, gcode, coord = self._z_offset(probe)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertIn('NEBULAOS_LOAD_CELL_CALIBRATE', str(ctx.exception))
        self.assertEqual(self.calls, [])
        self.assertEqual(probe.checks, 0)
        self.assertEqual(self.prompts[-1][0], 'Load cell not calibrated')
        self.assertIn(('Use automatic', 'NEBULAOS_LOAD_CELL_MODE MODE=auto'),
                      self.prompts[-1][2])

    # --- auto-calibrate -------------------------------------------------
    def test_auto_calibrate_auto_mode_checks_first_then_does_everything(self):
        probe = FakeModeProbe('auto')
        printer, gcode, coord = self._auto(probe)
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 2)    # cold preflight + hot refresh
        self.assertEqual(len(self.cleans), 1)
        # the Z-offset step inside follows the mode: raw (Run 14's
        # "auto-calibrate never raw" is lifted)
        self.assertEqual(self.calls[0]['arming'][0], raw_contact.ARM_RAW)
        self.assertIn(raw_contact.CALLER_AUTO_CALIBRATE, probe.plans)
        self.assertEqual(gcode.scripts_run[-1], 'SAVE_CONFIG')

    def test_auto_calibrate_refreshes_the_reference_hot_before_the_touch(self):
        probe = FakeModeProbe('auto', check_ok=[True, True])
        printer, gcode, coord = self._auto(probe)
        coord.mark_redo(('load_cell',), 'a shim was added at front left')
        at_check = []
        orig = probe.run_auto_check

        def check():
            at_check.append(list(gcode.scripts_run))
            return orig()
        probe.run_auto_check = check
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 2)
        self.assertEqual(at_check[0], [])              # cold: before motion
        hot = [s.split()[0] for s in at_check[1]]
        # after the soak (bed M190 65 C, nozzle M109 150 C, G4), nozzle
        # lifted, before the Z-offset touches
        self.assertEqual(hot[-6:], ['M109', 'G4', 'SAVE_GCODE_STATE', 'G90',
                                    'G1', 'RESTORE_GCODE_STATE'])
        self.assertIn('M190', hot)
        self.assertEqual(at_check[1][-2], 'G1 Z5.000 F1200')
        self.assertNotIn('_NEBULAOS_Z_OFFSET_CALIBRATE', hot)
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.calls[0]['arming'][0], raw_contact.ARM_RAW)
        # G105: the passed hot check is the load cell calibration in
        # automatic mode - recorded, its redo cleared
        lc = coord.get_status(0.)['history']['load_cell']
        self.assertIsNotNone(lc['done_at'])
        self.assertIsNone(lc['redo'])
        self.assertIn('Automatic check passed', lc['summary'])

    def test_auto_calibrate_stops_cleanly_on_a_failed_hot_refresh(self):
        probe = FakeModeProbe('auto', check_ok=[True, False])
        printer, gcode, coord = self._auto(probe)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertIn('at temperature failed', str(ctx.exception))
        self.assertIn('Calibration > Load Cell > Manual', str(ctx.exception))
        names = [s.split()[0] for s in gcode.scripts_run]
        self.assertNotIn('_NEBULAOS_Z_OFFSET_CALIBRATE', names)
        self.assertNotIn('BED_MESH_CALIBRATE', names)
        self.assertNotIn('SAVE_CONFIG', names)
        self.assertIn('TURN_OFF_HEATERS', names)      # heated for the soak: off again
        self.assertEqual(self.calls, [])               # no touch
        self.assertEqual(coord.auto_calibrate_state, 'error')
        journal = calibration_journal.read_journal(
            path=os.path.join(self.tmpdir, 'journal.json'))
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertFalse(journal['commit_requested'])
        self.assertEqual(self.prompts[-1][0], 'Automatic load cell check failed')
        self.assertIsNone(
            coord.get_status(0.)['history']['load_cell']['done_at'])

    def test_auto_calibrate_stops_cleanly_on_a_failed_check(self):
        probe = FakeModeProbe('auto', check_ok=False)
        printer, gcode, coord = self._auto(probe)
        with self.assertRaises(fake.CommandError) as ctx:
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertIn('automatic load cell check failed', str(ctx.exception))
        self.assertIn('Calibration > Load Cell > Manual', str(ctx.exception))
        self.assertEqual(gcode.scripts_run, [])           # no motion, no heat
        self.assertEqual(self.cleans, [])
        self.assertEqual(coord.auto_calibrate_state, 'error')
        self.assertIn('does not change', coord.auto_calibrate_error)
        journal = calibration_journal.read_journal(
            path=os.path.join(self.tmpdir, 'journal.json'))
        self.assertEqual(journal['state'], calibration_journal.STATE_ERROR)
        self.assertFalse(journal['commit_requested'])
        self.assertEqual(self.prompts[-1][0], 'Automatic load cell check failed')

    def test_auto_calibrate_manual_without_bottle_refuses_as_before(self):
        probe = FakeModeProbe('manual', calibrated=False)
        printer, gcode, coord = self._auto(probe)
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 0)
        self.assertEqual(gcode.scripts_run, [])
        self.assertEqual(self.prompts[-1][0], 'Load cell not calibrated')

    def test_auto_calibrate_manual_mode_is_calibrated_force(self):
        probe = FakeModeProbe('manual', calibrated=True)
        printer, gcode, coord = self._auto(probe)
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(probe.checks, 0)
        self.assertEqual(self.calls[0]['arming'],
                         (raw_contact.ARM_CALIBRATED, None))

    def test_compare_still_works_in_auto_mode(self):
        # the supervised tool arms its calibrated half explicitly
        probe = FakeModeProbe('auto', calibrated=True, reference=-240426)
        sensor = type('S', (), {'get_samples_per_second': lambda s: 80.})()
        probe.get_load_cell = lambda: type('LC', (), {
            'get_counts_per_gram': lambda s: 85.72,
            'get_sensor': lambda s: sensor})()
        probe.get_status = lambda e: {
            'is_calibrated': True, 'trigger_force': 75.,
            'force_safety_limit': 2000.}
        printer, gcode, coord = self._z_offset(probe)
        printer.add_object('toolhead', _Toolhead('xyz'))
        printer.add_object('print_stats', _Stats('standby'))
        orig_plan = probe.plan_arming

        def plan(caller, profile=None):
            if profile is not None:
                return raw_contact.ARM_RAW, profile
            return orig_plan(caller)
        probe.plan_arming = plan
        coord.cmd_raw_contact_compare(fake.FakeGCmd(
            {'SUPERVISED': '1', 'TRIGGER_COUNTS': '6400', 'POLARITY': '-1'}))
        self.assertEqual(self.calls[0]['arming'],
                         (raw_contact.ARM_CALIBRATED, None))
        self.assertEqual(self.calls[1]['arming'][1]['id'], 'candidate-6400')
        self.assertEqual(coord.raw_compare_state, 'complete')


class FakeZAdjust:
    """Stands in for [nebulaos_z_adjust]: records its calls into the same
    gcode script list, so the tests see the order against SAVE_CONFIG."""
    def __init__(self, gcode, fail=False):
        self.gcode = gcode
        self.fail = fail
        self.calls = []

    def reset_for_calibration(self):
        self.calls.append('reset')
        self.gcode.scripts_run.append('<z_adjust reset>')
        if self.fail:
            raise fake.CommandError("NEBULAOS_Z_ADJUST: NOT saved")

    def apply_saved(self, move=False):
        self.calls.append('apply')
        self.gcode.scripts_run.append('<z_adjust apply>')


class ZAdjustResetTest(unittest.TestCase):
    """G92: a new z_offset resets the saved Z offset adjustment to 0 before
    the SAVE_CONFIG that commits it - standalone and inside auto-calibrate."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.5, nozzle_contact_z=0.831)
        self.addCleanup(
            setattr, nebulaos_calibration.nebulaos_probe_pair,
            'measure_probe_nozzle_pair', orig)

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _standalone(self, fail=False):
        printer, gcode, coord = _build(
            FakeZOffsetProbe(is_calibrated=True), FakeProbeObj(),
            FakeZCompensate(home_x=20., home_y=25.))
        z_adjust = FakeZAdjust(gcode, fail=fail)
        printer.add_object('nebulaos_z_adjust', z_adjust)
        return printer, gcode, coord, z_adjust

    def _auto(self, nozzle_clean_ok=True):
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(is_calibrated=True), FakeProbeObj(z_offset=1.795),
            config_overrides={'journal_path': self.journal_path})

        def nozzle_clean(gcmd):
            if not nozzle_clean_ok:
                raise fake.CommandError("_NEBULAOS_NOZZLE_CLEAN: failed")
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = nozzle_clean
        z_adjust = FakeZAdjust(gcode)
        printer.add_object('nebulaos_z_adjust', z_adjust)
        return printer, gcode, coord, z_adjust

    def test_standalone_resets_before_save_config(self):
        printer, gcode, coord, z_adjust = self._standalone()
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(z_adjust.calls, ['reset'])
        self.assertEqual(gcode.scripts_run[-2:],
                         ['<z_adjust reset>', 'SAVE_CONFIG'])

    def test_standalone_without_z_adjust_still_saves(self):
        printer, gcode, coord = _build(
            FakeZOffsetProbe(is_calibrated=True), FakeProbeObj(),
            FakeZCompensate(home_x=20., home_y=25.))
        coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(gcode.scripts_run, ['SAVE_CONFIG'])

    def test_standalone_stops_before_save_config_if_reset_fails(self):
        printer, gcode, coord, z_adjust = self._standalone(fail=True)
        with self.assertRaises(fake.CommandError):
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertNotIn('SAVE_CONFIG', gcode.scripts_run)
        self.assertEqual(coord.z_offset_state, 'error')

    def test_rejected_measurement_keeps_the_adjustment(self):
        printer, gcode, coord, z_adjust = self._standalone()
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            lambda printer_, x, y, *a, **kw: _rejected_measurement(x, y)
        with self.assertRaises(fake.CommandError):
            coord.cmd_z_offset_calibrate(fake.FakeGCmd({}))
        self.assertEqual(z_adjust.calls, [])

    def test_auto_calibrate_resets_once_before_save_config(self):
        printer, gcode, coord, z_adjust = self._auto()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(z_adjust.calls, ['reset'])
        names = [s.split()[0] for s in gcode.scripts_run]
        self.assertEqual(names[-3:],
                         ['BED_MESH_CALIBRATE', '<z_adjust', 'SAVE_CONFIG'])

    def test_auto_calibrate_zeroes_live_offset_before_nozzle_clean(self):
        # C5: live only - the saved adjustment is not touched there.
        printer, gcode, coord, z_adjust = self._auto()
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        i = gcode.scripts_run.index('_NEBULAOS_NOZZLE_CLEAN')
        self.assertEqual(gcode.scripts_run[i - 1],
                         'SET_GCODE_OFFSET Z=0 MOVE=0')
        self.assertLess(i, gcode.scripts_run.index('<z_adjust reset>'))

    def test_failed_auto_calibrate_gives_the_saved_adjustment_back(self):
        printer, gcode, coord, z_adjust = self._auto(nozzle_clean_ok=False)
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(z_adjust.calls, ['apply'])
        self.assertEqual(gcode.scripts_run[-1], '<z_adjust apply>')


class RecordingProbeOffsets(FakeProbeOffsets):
    """Logs every live z_offset write next to the gcode run so far."""
    def __init__(self, gcode, z_offset):
        self.__dict__['log'] = []
        self.__dict__['gcode'] = gcode
        FakeProbeOffsets.__init__(self, 0., 27., z_offset)

    def __setattr__(self, name, value):
        if name == 'z_offset' and 'z_offset' in self.__dict__:
            self.log.append((value, list(self.gcode.scripts_run)))
        self.__dict__[name] = value


class AutoCalibrateMeshBeforeLiveOffsetTest(unittest.TestCase):
    """C2: the axes are homed with the OLD z_offset; the mesh must be probed
    with that same value, and the new one goes live only after the mesh."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            _stub_pair(probe_trigger_z=2.5, nozzle_contact_z=0.831)
        self.addCleanup(
            setattr, nebulaos_calibration.nebulaos_probe_pair,
            'measure_probe_nozzle_pair', orig)

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_mesh_runs_with_the_old_offset_then_the_new_one_goes_live(self):
        probe_obj = FakeProbeObj(z_offset=1.795)
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(is_calibrated=True), probe_obj,
            config_overrides={'journal_path':
                              os.path.join(self.tmpdir, 'j.json')})
        probe_obj.probe_offsets = RecordingProbeOffsets(gcode, 1.795)
        seen = {}
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda gcmd: None
        gcode.commands['BED_MESH_CALIBRATE'] = lambda gcmd: seen.setdefault(
            'z_offset_during_mesh', probe_obj.probe_offsets.z_offset)
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertAlmostEqual(seen['z_offset_during_mesh'], 1.795)
        log = probe_obj.probe_offsets.log
        self.assertEqual(len(log), 1)
        value, before = log[0]
        self.assertAlmostEqual(value, 1.669, places=9)
        self.assertEqual(before[-1].split()[0], 'BED_MESH_CALIBRATE')
        self.assertNotIn('SAVE_CONFIG', before)
        # Staged for SAVE_CONFIG by the Z-offset step, as before.
        staged = printer.lookup_object('configfile').set_calls
        self.assertEqual([c[:2] for c in staged], [('bltouch', 'z_offset')])

    def test_precise_mesh_setting_adds_its_probe_args(self):
        # #37: Auto Calibration's mesh follows the "Precise bed mesh" switch.
        class Precise:
            def __init__(self, args):
                self.args = args

            def probe_args(self, eventtime=None):
                return self.args
        for args, expected in (
                ('SAMPLES=2 SAMPLES_RESULT=average', {'SAMPLES': '2',
                                                      'SAMPLES_RESULT': 'average'}),
                ('', {})):
            probe_obj = FakeProbeObj(z_offset=1.795)
            printer, gcode, coord = _build_auto_calibrate(
                FakeZOffsetProbe(is_calibrated=True), probe_obj,
                config_overrides={'journal_path':
                                  os.path.join(self.tmpdir, 'p%d.json' % len(args))})
            probe_obj.probe_offsets = RecordingProbeOffsets(gcode, 1.795)
            printer.add_object('nebulaos_precise_mesh', Precise(args))
            seen = []
            gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda gcmd: None
            gcode.commands['BED_MESH_CALIBRATE'] = lambda gcmd: seen.append(
                dict(gcmd._params))
            with self.assertRaises(RestartTriggered):
                coord.cmd_auto_calibrate(fake.FakeGCmd({}))
            self.assertEqual(len(seen), 1)
            params = {k: v for k, v in seen[0].items() if k != 'PROFILE'}
            self.assertEqual(params, expected, args)

    def test_failed_mesh_never_applies_the_new_offset_live(self):
        probe_obj = FakeProbeObj(z_offset=1.795)
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(is_calibrated=True), probe_obj,
            config_overrides={'journal_path':
                              os.path.join(self.tmpdir, 'j.json')})
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda gcmd: None

        def mesh_fails(gcmd):
            raise fake.CommandError("BED_MESH_CALIBRATE: probe failed")
        gcode.commands['BED_MESH_CALIBRATE'] = mesh_fails
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertAlmostEqual(probe_obj.probe_offsets.z_offset, 1.795)


class BusyTest(unittest.TestCase):
    """G91: get_status()['busy'] while any guided flow runs or waits."""
    FLOWS = ('z_offset_state', 'raw_compare_state', 'bootstrap_sim_state',
             'auto_calibrate_state', 'esteps_state', 'input_shaper_state')

    def test_idle_is_not_busy(self):
        printer, gcode, coord = _build()
        self.assertIs(coord.get_status(0.)['busy'], False)

    def test_each_flow_running_or_waiting_is_busy(self):
        for attr in self.FLOWS:
            for state in ('running', 'awaiting_continue',
                          'awaiting_measurement', 'awaiting_confirmation',
                          'awaiting_x_mount', 'awaiting_y_mount',
                          'commit_requested'):
                printer, gcode, coord = _build()
                setattr(coord, attr, state)
                self.assertIs(coord.get_status(0.)['busy'], True,
                              (attr, state))

    def test_finished_flows_are_not_busy(self):
        for state in ('idle', 'complete', 'error', 'cancelled',
                      'capability_unqualified',
                      'measurement_quality_failure'):
            printer, gcode, coord = _build()
            for attr in self.FLOWS:
                setattr(coord, attr, state)
            self.assertIs(coord.get_status(0.)['busy'], False, state)

    def test_busy_during_auto_calibrate_and_not_after_a_failure(self):
        tmpdir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmpdir, ignore_errors=True)
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(is_calibrated=True), FakeProbeObj(),
            config_overrides={'journal_path': os.path.join(tmpdir, 'j.json')})
        seen = []

        def nozzle_clean(gcmd):
            seen.append(coord.get_status(0.)['busy'])
            raise fake.CommandError("_NEBULAOS_NOZZLE_CLEAN: failed")
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = nozzle_clean
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(seen, [True])
        self.assertIs(coord.get_status(0.)['busy'], False)


# ----------------------------------------------------------------------
# G109 (Run 20): Input Shaper / E-Steps prompts close, live phase, graphs
# ----------------------------------------------------------------------
class RecordingGCode(DispatchingFakeGCode):
    """Records raw prompt lines and feeds respond_info through the output
    handlers, like the real gcode object (Klipper prefixes '// ')."""

    def __init__(self):
        DispatchingFakeGCode.__init__(self)
        self.raw = []
        self.handlers = []

    def register_output_handler(self, cb):
        self.handlers.append(cb)

    def respond_raw(self, msg):
        self.raw.append(msg)
        for cb in self.handlers:
            cb(msg)

    def respond_info(self, msg):
        for line in msg.split('\n'):
            self.respond_raw("// " + line)


def _write_shaper_csv(path):
    names = ["zv(59.0)", "mzv(52.4)", "ei(63.2)"]
    with open(path, "w") as f:
        f.write("freq,psd_x,psd_y,psd_z,psd_xyz,shapers:," + ",".join(names) + "\n")
        fr = 5.0
        while fr < 133.0:
            p = 1e3 / (1 + ((fr - 48.0) / 4.0) ** 2) + 30.0
            f.write("%.1f,%.3e,%.3e,%.3e,%.3e,," % (fr, p * .8, p * .1, p * .1, p)
                    + ",".join("%.3f" % (1.0 / (1 + (fr / 50.0) ** 2),) for _ in names)
                    + "\n")
            fr += 0.2


class G109InputShaperFeedbackTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        self.seen = []

    def _build(self, graph_ok=True, csv=True):
        printer = fake.FakePrinter()
        gcode = RecordingGCode()
        printer.add_object('gcode', gcode)
        printer.add_object('probe', FakeProbeObj())
        printer.add_object('configfile', FakeConfigFile())
        printer.add_object('resonance_tester', object())
        shaper = FakeInputShaper()
        printer.add_object('input_shaper', shaper)
        results = {'X': ('mzv', 52.4), 'Y': ('ei', 38.7)}
        test = self

        def fake_shaper_calibrate(gcmd):
            axis = gcmd.get('AXIS').upper()
            gcode.respond_info("Testing axis %s" % axis.lower())
            gcode.respond_info("Testing frequency 45 Hz")
            test.seen.append(coord._progress(0)['detail'])
            gcode.respond_info("Calculating the best input shaper parameters for %s axis" % axis.lower())
            test.seen.append(coord._progress(0)['detail'])
            gcode.respond_info("Fitted shaper 'mzv' frequency = 52.4 Hz (vibrations = 2.1%, smoothing ~= 0.061)")
            gcode.respond_info("To avoid too much smoothing with 'mzv', suggested max_accel <= 7000 mm/sec^2")
            gcode.respond_info("Fitted shaper 'ei' frequency = 38.7 Hz (vibrations = 1.0%, smoothing ~= 0.090)")
            gcode.respond_info("To avoid too much smoothing with 'ei', suggested max_accel <= 4400 mm/sec^2")
            t, f = results[axis]
            getattr(shaper, axis.lower()).params.shaper_type = t
            getattr(shaper, axis.lower()).params.shaper_freq = f
            gcode.respond_info("Recommended shaper_type_%s = %s, shaper_freq_%s = %.1f Hz"
                               % (axis.lower(), t, axis.lower(), f))
            if csv:
                path = os.path.join(test.tmpdir, 'calibration_data_%s_x.csv' % axis.lower())
                _write_shaper_csv(path)
                gcode.respond_info("Shaper calibration data written to %s file" % path)
        gcode.commands['SHAPER_CALIBRATE'] = fake_shaper_calibrate

        values = {'input_shaper_journal_path': os.path.join(self.tmpdir, 'is.json'),
                  'shaper_graph_config_dir': os.path.join(self.tmpdir, 'config', 'input_shaper'),
                  'reference_x': '20', 'reference_y': '25'}
        _isolate_history(values)
        config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
        coord = nebulaos_calibration.NebulaOSCalibration(config)
        config.assert_all_consumed()

        def draw(args):
            test.graph_args = args
            if graph_ok:
                for out in args[4:]:
                    os.makedirs(os.path.dirname(out), exist_ok=True)
                    with open(out, 'wb') as f:
                        f.write(b'\x89PNG')
            return types.SimpleNamespace(poll=lambda: 0, returncode=0 if graph_ok else 1,
                                         stderr=io.BytesIO(b'' if graph_ok else b'ImportError: no matplotlib'))
        coord._start_graph_process = draw
        return gcode, coord

    def test_continue_closes_the_prompt_before_measuring(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        gcode.raw[:] = []
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.raw[0], "// action:prompt_end")
        self.assertIn("// action:prompt_show", gcode.raw)   # then "move the sensor"

    def test_live_phase_detail(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertTrue(self.seen[0].startswith("Shaking X: 45 Hz"), self.seen)
        self.assertEqual(self.seen[1], "Calculating the best shaper for X...")
        st = coord.get_status(0)
        self.assertEqual(st['input_shaper_phase'], '')       # back to waiting
        self.assertEqual(st['input_shaper_state'], 'awaiting_y_mount')

    def test_axis_result_with_fit_details_and_graph(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'GRAPHS': '1'}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        x = coord.get_status(0)['input_shaper_axes']['x']
        self.assertEqual((x['type'], x['freq'], x['vibrations'], x['smoothing'], x['max_accel']),
                         ('mzv', 52.4, 2.1, 0.061, 7000.0))
        self.assertEqual(x['graph'], os.path.join(self.tmpdir, 'input_shaper_x.png'))
        self.assertEqual(x['graph_error'], '')
        self.assertEqual(self.graph_args[1:4], ['x', 'mzv', '52.4'])
        self.assertTrue(self.graph_args[5].endswith(os.path.join('config', 'input_shaper', 'shaper_x.png')))

    def test_graphs_0_draws_nothing(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'GRAPHS': '0'}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        st = coord.get_status(0)
        self.assertFalse(st['input_shaper_graphs_enabled'])
        self.assertEqual(st['input_shaper_axes']['x']['graph'], '')
        self.assertFalse(hasattr(self, 'graph_args'))

    def test_no_graphs_by_default(self):
        # G113: a Mainsail/console start without GRAPHS draws none
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        st = coord.get_status(0)
        self.assertFalse(st['input_shaper_graphs_enabled'])
        self.assertEqual(st['input_shaper_axes']['x']['graph'], '')
        self.assertFalse(hasattr(self, 'graph_args'))

    def test_a_failed_graph_never_fails_the_calibration(self):
        gcode, coord = self._build(graph_ok=False)
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'GRAPHS': '1'}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        st = coord.get_status(0)
        self.assertEqual(st['input_shaper_state'], 'awaiting_y_mount')
        self.assertEqual(st['input_shaper_axes']['x']['graph'], '')
        self.assertIn('no matplotlib', st['input_shaper_axes']['x']['graph_error'])

    def test_no_csv_is_a_graph_error_only(self):
        gcode, coord = self._build(csv=False)
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'GRAPHS': '1'}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        x = coord.get_status(0)['input_shaper_axes']['x']
        self.assertEqual(x['graph'], '')
        self.assertTrue(x['graph_error'])

    def test_both_axes_survive_the_restart_and_the_prompt_is_closed_before_save(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'GRAPHS': '1'}))
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        gcode.raw[:] = []
        with self.assertRaises(RestartTriggered):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.raw[-1], "// action:prompt_end")
        self.assertEqual(gcode.scripts_run[-1], 'SAVE_CONFIG')
        # a fresh Klippy after SAVE_CONFIG (verification passes)
        gcode2, coord2 = self._build()
        shaper = coord2.printer.lookup_object('input_shaper')
        shaper.x.params.shaper_type, shaper.x.params.shaper_freq = 'mzv', 52.4
        shaper.y.params.shaper_type, shaper.y.params.shaper_freq = 'ei', 38.7
        coord2._handle_ready()
        st = coord2.get_status(0)
        self.assertEqual(st['input_shaper_state'], 'complete')
        self.assertEqual(sorted(st['input_shaper_axes']), ['x', 'y'])
        self.assertEqual(st['input_shaper_axes']['y']['type'], 'ei')
        self.assertTrue(st['input_shaper_axes']['y']['graph'].endswith('input_shaper_y.png'))

    def test_error_closes_the_prompt_and_resets_the_phase(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))

        def boom(gcmd):
            gcode.respond_info("Testing frequency 20 Hz")
            raise fake.CommandError("accelerometer: no data")
        gcode.commands['SHAPER_CALIBRATE'] = boom
        gcode.raw[:] = []
        with self.assertRaises(fake.CommandError):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.raw[-1], "// action:prompt_end")
        st = coord.get_status(0)
        self.assertEqual(st['input_shaper_phase'], '')
        self.assertEqual(st['input_shaper_state'], 'error')

    def test_cancel_resets_the_phase(self):
        gcode, coord = self._build()
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        coord.cmd_input_shaper_cancel(fake.FakeGCmd({}))
        self.assertEqual(coord.get_status(0)['input_shaper_phase'], '')
        self.assertIn("// action:prompt_end", gcode.raw[-2:])

    def test_wait_child_times_out_without_blocking(self):
        gcode, coord = self._build()
        killed = []
        proc = types.SimpleNamespace(poll=lambda: None, kill=lambda: killed.append(1),
                                     wait=lambda: None, stderr=None, returncode=None)
        rc, err = coord._wait_child(proc, 1.0)
        self.assertIsNone(rc)
        self.assertEqual(killed, [1])
        self.assertIn("longer than", err)


class G109HardeningTest(unittest.TestCase):
    """Verifier notes (Run 20): the console reader never raises into
    upstream respond_raw; the real child's stderr is read from a file."""

    def _coord(self):
        printer = fake.FakePrinter()
        gcode = RecordingGCode()
        printer.add_object('gcode', gcode)
        printer.add_object('probe', FakeProbeObj())
        printer.add_object('configfile', FakeConfigFile())
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, True)
        values = {'reference_x': '20', 'reference_y': '25',
                  'input_shaper_journal_path': os.path.join(tmp, 'is.json'),
                  'shaper_graph_config_dir': os.path.join(tmp, 'cfg')}
        _isolate_history(values)
        config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
        return printer, nebulaos_calibration.NebulaOSCalibration(config), tmp

    def test_a_bad_console_line_never_raises(self):
        printer, coord, tmp = self._coord()
        coord.input_shaper_phase = 'measuring'
        def boom(msg):
            raise ValueError("unexpected")
        coord._read_shaper_line = boom
        coord._handle_gcode_output("// Testing frequency 45 Hz")   # no exception

    def test_real_child_reports_its_error_through_the_file(self):
        printer, coord, tmp = self._coord()
        import time as _time
        printer.get_reactor = lambda: types.SimpleNamespace(
            monotonic=_time.monotonic,
            pause=lambda t: (_time.sleep(max(0., t - _time.monotonic())), _time.monotonic())[1])
        proc = coord._start_graph_process(
            [os.path.join(tmp, 'missing.csv'), 'x', 'mzv', '52.4', os.path.join(tmp, 's.png')])
        rc, err = coord._wait_child(proc, 60.)
        self.assertEqual(rc, 1)
        self.assertIn("missing.csv", err)
        self.assertTrue(proc.stderr.closed)


class G109EStepsPromptTest(unittest.TestCase):
    def _build(self):
        printer = fake.FakePrinter()
        gcode = RecordingGCode()
        printer.add_object('gcode', gcode)
        printer.add_object('probe', FakeProbeObj())
        printer.add_object('configfile', FakeConfigFile())
        stepper = types.SimpleNamespace(get_rotation_distance=lambda: (7.53, 200))
        printer.add_object('extruder', types.SimpleNamespace(
            extruder_stepper=types.SimpleNamespace(stepper=stepper)))
        values = {'reference_x': '20', 'reference_y': '25'}
        _isolate_history(values)
        config = fake.FakeConfig(values, section='nebulaos_calibration', printer=printer)
        coord = nebulaos_calibration.NebulaOSCalibration(config)
        return gcode, coord

    def test_start_extrusion_closes_the_mark_prompt_first(self):
        gcode, coord = self._build()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        gcode.raw[:] = []
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(gcode.raw[0], "// action:prompt_end")
        self.assertLess(gcode.raw.index("// action:prompt_end"),
                        len(gcode.raw) - 1)

    def test_a_rejected_measurement_closes_the_prompt(self):
        gcode, coord = self._build()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        gcode.raw[:] = []
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '10'}))
        self.assertEqual(gcode.raw[-1], "// action:prompt_end")


if __name__ == '__main__':
    unittest.main()


# ----------------------------------------------------------------------
# G104/G105 (Run 19): progress, last_result, history,
# NEBULAOS_CALIBRATION_RECORD, staleness rules
# ----------------------------------------------------------------------
import json

from . import nebulaos_calibration_history as calibration_history


class FakeHeaterStatus:
    def __init__(self, temperature, target):
        self.temperature = temperature
        self.target = target

    def get_status(self, eventtime):
        return {'temperature': self.temperature, 'target': self.target}


class FakeMeshCalibrate:
    def __init__(self, x_count, y_count):
        self.mesh_config = {'x_count': x_count, 'y_count': y_count}


class FakeMeshWithMatrix(FakeBedMesh):
    def __init__(self, matrix, x_count=9, y_count=9, **kw):
        super().__init__(**kw)
        self.matrix = matrix
        self.bmc = FakeMeshCalibrate(x_count, y_count)

    def get_status(self, eventtime):
        st = super().get_status(eventtime)
        st['probed_matrix'] = self.matrix
        return st


class FakeProbeObjWithSamples(FakeProbeObj):
    def __init__(self, samples=1, **kw):
        super().__init__(**kw)
        self.samples = samples

    def get_probe_params(self, gcmd=None):
        return {'samples': self.samples}


MATRIX = [[0.10, 0.05, -0.05], [0.20, 0.00, -0.10]]     # 3x2, range 0.30


class AutoCalibrateProgressTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')
        self.history_path = os.path.join(self.tmpdir,
                                         'calibration_history.json')

    def _run(self, probe=None, samples=1, touches=3, mesh_events=0,
             nozzle_clean_ok=True):
        probe = probe if probe is not None else FakeZOffsetProbe(True)
        probe_obj = FakeProbeObjWithSamples(samples=samples, z_offset=1.795)
        printer, gcode, coord = _build_auto_calibrate(
            probe, probe_obj, bed_mesh=FakeMeshWithMatrix(MATRIX),
            config_overrides={'journal_path': self.journal_path})
        printer.add_object('heater_bed', FakeHeaterStatus(61.4, 65.))
        printer.add_object('extruder', FakeHeaterStatus(148., 150.))
        seen = []

        def snap(name):
            seen.append((name, coord.get_status(0.)['progress']))
        orig_run = gcode.run_script_from_command

        def run(script):
            snap(script.split()[0])
            return orig_run(script)
        gcode.run_script_from_command = run

        def clean(gcmd):
            if not nozzle_clean_ok:
                raise fake.CommandError("simulated nozzle clean failure")
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = clean

        def mesh(gcmd):
            for _ in range(mesh_events):
                printer.send_event('probe:update_results', [None])
            snap('mesh-probed')
        gcode.commands['BED_MESH_CALIBRATE'] = mesh

        def measure(printer_, x, y, *a, **kw):
            for n in range(1, touches + 1):
                printer_.send_event('nebulaos:contact_touch', n, touches)
                snap('touch')
            return _accepted_measurement(x, y, 2.5, 0.831)
        orig = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            measure
        self.addCleanup(setattr, nebulaos_calibration.nebulaos_probe_pair,
                        'measure_probe_nozzle_pair', orig)
        if nozzle_clean_ok:
            with self.assertRaises(RestartTriggered):
                coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        else:
            with self.assertRaises(fake.CommandError):
                coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        return printer, gcode, coord, seen

    def test_idle_progress_is_null_and_history_has_every_key(self):
        printer, gcode, coord = _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})
        st = coord.get_status(0.)
        self.assertIsNone(st['progress'])
        self.assertIsNone(st['last_result'])
        self.assertEqual(sorted(st['history']),
                         sorted(calibration_history.FLOWS))
        self.assertEqual(st['history']['pid'],
                         {'done_at': None, 'summary': '', 'redo': None})
        self.assertEqual(coord.history_path, self.history_path)

    def test_steps_in_order_with_labels(self):
        printer, gcode, coord, seen = self._run()
        steps = {}
        for name, p in seen:
            self.assertEqual(p['flow'], 'auto_calibrate')
            self.assertEqual(p['total'], 10)
            steps.setdefault(name, p['step'])
        self.assertEqual(steps['G28'], 2)
        self.assertEqual(steps['_NEBULAOS_NOZZLE_CLEAN'], 3)
        self.assertEqual(steps['M140'], 3)     # G102: bed wait in the clean step
        self.assertEqual(steps['M104'], 4)
        self.assertEqual(steps['G4'], 5)
        self.assertEqual(steps['touch'], 7)
        self.assertEqual(steps['BED_MESH_CALIBRATE'], 8)
        self.assertEqual(steps['SAVE_CONFIG'], 9)
        order = [p['step'] for _, p in seen]
        self.assertEqual(order, sorted(order))
        save = dict(seen)['SAVE_CONFIG']
        self.assertEqual(save['label'], "Saving (Klipper restarts)")
        self.assertEqual(save['key'], 'commit')
        touch = dict(seen)['touch']
        self.assertEqual((touch['key'], touch['label']),
                         ('localized_z_offset', 'Measuring the Z offset'))

    def test_first_step_is_the_load_cell_check_and_hot_check_is_step_6(self):
        probe = FakeModeProbe('auto')
        at_check = []
        printer_box = []
        orig = probe.run_auto_check

        def check():
            at_check.append(printer_box[0].get_status(0.)['progress']['step'])
            return orig()
        probe.run_auto_check = check
        printer, gcode, coord = _build_auto_calibrate(
            probe, FakeProbeObj(z_offset=1.795),
            config_overrides={'journal_path': self.journal_path})
        printer_box.append(coord)
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda g: None
        gcode.commands['_NEBULAOS_Z_OFFSET_CALIBRATE'] = \
            coord.cmd_z_offset_calibrate
        orig_m = nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair
        nebulaos_calibration.nebulaos_probe_pair.measure_probe_nozzle_pair = \
            lambda printer_, x, y, *a, **kw: _accepted_measurement(
                x, y, 2.5, 0.831)
        self.addCleanup(setattr, nebulaos_calibration.nebulaos_probe_pair,
                        'measure_probe_nozzle_pair', orig_m)
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        self.assertEqual(at_check, [1, 6])

    def test_heating_detail_shows_live_temperatures(self):
        printer, gcode, coord, seen = self._run()
        self.assertEqual(dict(seen)['M190']['detail'],
                         "bed 61/65 C, nozzle 148/150 C")
        self.assertEqual(dict(seen)['G28']['detail'], '')

    def test_touch_count(self):
        printer, gcode, coord, seen = self._run(touches=3)
        details = [p['detail'] for name, p in seen if name == 'touch']
        self.assertEqual(details, ['touch 1 of 3', 'touch 2 of 3',
                                   'touch 3 of 3'])

    def test_bed_mesh_point_count(self):
        printer, gcode, coord, seen = self._run(samples=2, mesh_events=5)
        self.assertEqual(dict(seen)['BED_MESH_CALIBRATE']['detail'],
                         'point 1 of 81')
        self.assertEqual(dict(seen)['mesh-probed']['detail'],
                         'point 3 of 81')

    def test_bed_mesh_point_count_unobservable_is_empty(self):
        printer, gcode, coord, seen = self._run()
        printer.objects['bed_mesh'].bmc = None
        coord._auto_step = 8
        self.assertEqual(coord.get_status(0.)['progress']['detail'], '')

    def test_last_result_and_history_survive_the_save_config_restart(self):
        self._run()
        # the restart: a NEW process reads the journal and the history
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=FakeProbeObj(z_offset=1.669),
            bed_mesh=FakeBedMesh(profile_name=''
                                 , profiles={'default': {}}),
            config_overrides={'journal_path': self.journal_path})
        self.assertIsNone(coord.get_status(0.)['last_result'])
        printer.send_event('klippy:ready')
        st = coord.get_status(0.)
        self.assertIsNone(st['progress'])
        res = st['last_result']
        self.assertEqual(res['flow'], 'auto_calibrate')
        self.assertTrue(res['ok'])
        self.assertEqual(res['summary'], ["Z offset 1.669 mm (was 1.795)",
                                          "Bed mesh 3x2, range 0.30 mm"])
        self.assertEqual((res['error_step'], res['error'], res['advice']),
                         ('', '', ''))
        self.assertIsInstance(res['finished_at'], float)
        h = st['history']['auto_calibrate']
        self.assertEqual(h['summary'], "Z offset 1.669 mm, mesh range 0.30 mm")
        self.assertIsNotNone(h['done_at'])
        self.assertIsNone(h['redo'])
        # and it is on disk for the next restart too
        printer2, _, coord2 = _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})
        self.assertEqual(coord2.get_status(0.)['last_result'], res)

    def test_z_adjustment_reset_is_on_the_end_screen(self):
        lines = nebulaos_calibration.auto_calibrate_summary(
            1.7, 1.75, {'probed_matrix': MATRIX}, 0.05)
        self.assertEqual(lines[-1], "Z adjustment reset to 0 (was +0.050 mm)")
        self.assertEqual(len(nebulaos_calibration.auto_calibrate_summary(
            1.7, 1.75, {}, 0.)), 1)

    def test_verification_mismatch_is_a_failure_at_verifying(self):
        self._run()
        printer, gcode, coord = _build_auto_calibrate(
            probe_obj=FakeProbeObj(z_offset=9.0),
            config_overrides={'journal_path': self.journal_path})
        printer.send_event('klippy:ready')
        res = coord.get_status(0.)['last_result']
        self.assertFalse(res['ok'])
        self.assertEqual(res['error_step'], 'Verifying')
        self.assertIn('bltouch.z_offset', res['error'])
        self.assertTrue(res['advice'])
        self.assertIsNone(
            coord.get_status(0.)['history']['auto_calibrate']['done_at'])

    def test_failure_names_the_step_why_and_what_to_do(self):
        printer, gcode, coord, seen = self._run(nozzle_clean_ok=False)
        st = coord.get_status(0.)
        self.assertIsNone(st['progress'])
        res = st['last_result']
        self.assertFalse(res['ok'])
        self.assertEqual(res['error_step'], 'Nozzle clean')
        self.assertIn('simulated nozzle clean failure', res['error'])
        self.assertIn('wipe pad', res['advice'])
        with open(self.history_path) as f:
            self.assertEqual(json.load(f)['last_result'], res)

    def test_cancel_is_reported_as_cancelled(self):
        printer, gcode, coord = _build_auto_calibrate(
            FakeZOffsetProbe(True),
            config_overrides={'journal_path': self.journal_path})
        gcode.commands['G28'] = lambda g: coord.cmd_calibration_cancel(
            fake.FakeGCmd({}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))
        res = coord.get_status(0.)['last_result']
        self.assertEqual((res['ok'], res['error_step'], res['error'],
                          res['advice']), (False, 'Homing', 'Cancelled', ''))

    def test_new_run_clears_the_previous_result(self):
        printer, gcode, coord, seen = self._run(nozzle_clean_ok=False)
        self.assertIsNotNone(coord.get_status(0.)['last_result'])
        gcode.commands['G28'] = lambda g: self.assertIsNone(
            coord.get_status(0.)['last_result'])
        gcode.commands['_NEBULAOS_NOZZLE_CLEAN'] = lambda g: None
        with self.assertRaises(RestartTriggered):
            coord.cmd_auto_calibrate(fake.FakeGCmd({}))

    def test_status_values_are_copies(self):
        printer, gcode, coord = _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})
        st = coord.get_status(0.)
        st['history']['pid']['summary'] = 'changed'
        self.assertEqual(coord.get_status(0.)['history']['pid']['summary'], '')


class CalibrationRecordTest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        self.journal_path = os.path.join(self.tmpdir, 'journal.json')

    def _coord(self):
        return _build_auto_calibrate(
            config_overrides={'journal_path': self.journal_path})

    def _record(self, coord, **params):
        gcmd = fake.FakeGCmd({k: str(v) for k, v in params.items()})
        coord.cmd_calibration_record(gcmd)
        return gcmd

    def test_records_and_persists(self):
        printer, gcode, coord = self._coord()
        self._record(coord, FLOW='PID',
                     SUMMARY='"Bed 65 C, hotend 230 C"')
        h = coord.get_status(0.)['history']['pid']
        self.assertEqual(h['summary'], 'Bed 65 C, hotend 230 C')
        self.assertIsNotNone(h['done_at'])
        printer2, _, coord2 = self._coord()
        self.assertEqual(coord2.get_status(0.)['history']['pid'], h)

    def test_unknown_flow_is_refused(self):
        printer, gcode, coord = self._coord()
        for flow in ('', 'nonsense', 'auto_calibrate', 'load_cell',
                     'bed_tram', 'esteps', 'input_shaper'):
            with self.assertRaises(fake.CommandError):
                self._record(coord, FLOW=flow, SUMMARY='x')
        self.assertFalse(os.path.exists(coord.history_path))

    def test_summary_is_sanitised_and_capped(self):
        printer, gcode, coord = self._coord()
        self._record(coord, FLOW='skew', SUMMARY='a\x1b[31m\tb\n  c' + 'x' * 300)
        s = coord.get_status(0.)['history']['skew']['summary']
        self.assertTrue(s.startswith('a [31m b c'))
        self.assertEqual(len(s), calibration_history.MAX_SUMMARY_LEN)
        self.assertTrue(s.endswith('...'))
        self.assertTrue(all(c.isprintable() for c in s))

    def test_axis_twist_makes_auto_calibrate_stale_and_a_new_run_clears_it(self):
        printer, gcode, coord = self._coord()
        self._record(coord, FLOW='axis_twist', SUMMARY='X and Y')
        self.assertEqual(
            coord.get_status(0.)['history']['auto_calibrate']['redo'],
            'Axis Twist changed')
        coord.record_flow('auto_calibrate', 'Z offset 1.700 mm')
        self.assertIsNone(
            coord.get_status(0.)['history']['auto_calibrate']['redo'])

    def test_corrupt_history_file_starts_empty_with_a_warning(self):
        with open(os.path.join(self.tmpdir, 'calibration_history.json'),
                  'w') as f:
            f.write('{not json')
        with self.assertLogs(level='WARNING'):
            printer, gcode, coord = self._coord()
        said = []
        gcode.respond_info = said.append
        st = coord.get_status(0.)
        self.assertIsNone(st['last_result'])
        self.assertIsNone(st['history']['pid']['done_at'])
        printer.send_event('klippy:ready')
        self.assertTrue(any('unreadable' in s for s in said))
        # and the next write repairs it
        self._record(coord, FLOW='pid', SUMMARY='ok')
        printer2, _, coord2 = self._coord()
        self.assertEqual(coord2.get_status(0.)['history']['pid']['summary'],
                         'ok')

    def test_unwritable_history_never_fails_the_record(self):
        printer, gcode, coord = self._coord()
        blocker = os.path.join(self.tmpdir, 'file')
        open(blocker, 'w').close()
        coord.history_path = os.path.join(blocker, 'sub', 'h.json')
        with self.assertLogs(level='ERROR'):
            self._record(coord, FLOW='pid', SUMMARY='ok')
        self.assertEqual(coord.get_status(0.)['history']['pid']['summary'],
                         'ok')


class ControlAutoTune(object):
    """Stand-in for upstream pid_calibrate.ControlAutoTune (matched by its
    class name, like the real one)."""
    def __init__(self, target, peaks):
        self.calibrate_temp = target
        self.peaks = peaks
        self.heating = False


class FakePidHeater(object):
    def __init__(self, control, temp):
        self.control = control
        self.temp = temp

    def get_status(self, eventtime):
        return {'temperature': self.temp, 'target': self.control.calibrate_temp}


class PidProgressTest(unittest.TestCase):
    """G119 (Run 22): PID_CALIBRATE progress from the autotune's own peaks."""

    def _coord(self, heaters):
        printer, gcode, coord = _build_esteps()
        printer.add_object('heaters', types.SimpleNamespace(heaters=heaters))
        return coord

    def test_no_pid_running_no_progress(self):
        coord = self._coord({'heater_bed': types.SimpleNamespace(control=object())})
        self.assertIsNone(coord.get_status(0.)['progress'])

    def test_heating_then_cycles_with_time_left(self):
        ctl = ControlAutoTune(65., [(0., 10.)])
        coord = self._coord({'heater_bed': FakePidHeater(ctl, 52.4)})
        p = coord.get_status(0.)['progress']
        self.assertEqual((p['flow'], p['step'], p['total'], p['key']), ('pid', 1, 2, 'heating'))
        self.assertEqual(p['detail'], "Bed 52/65 C")
        ctl.peaks.append((66.0, 400.))                    # first switch (target reached)
        p = coord.get_status(0.)['progress']
        self.assertEqual((p['step'], p['detail']), (2, "Bed 52 C, cycle 1 of 6"))
        ctl.peaks += [(60.1, 490.), (65.8, 580.), (60.2, 670.)]   # 90 s per peak
        p = coord.get_status(0.)['progress']
        # 5 peaks: cycle (4+1)//2 = 2; 7 peaks to go x 90 s = 10.5 min -> 10
        self.assertEqual(p['detail'], "Bed 52 C, cycle 2 of 6, about 10 min left")

    def test_last_cycle_never_goes_past_6(self):
        peaks = [(0., 0.)] + [(65., 100. + 60 * i) for i in range(11)]
        coord = self._coord({'extruder': FakePidHeater(ControlAutoTune(230., peaks), 229.6)})
        p = coord.get_status(0.)['progress']
        self.assertEqual(p['detail'], "Hotend 230 C, cycle 6 of 6, about 1 min left")


class GuidedFlowProgressTest(unittest.TestCase):
    def test_esteps_progress_and_result(self):
        printer, gcode, coord = _build_esteps(FakeExtruderObj(rotation_distance=7.5))
        seen = []
        orig_run = gcode.run_script_from_command

        def run(script):
            p = coord.get_status(0.)['progress']
            seen.append((script.split()[0], p and p['step']))
            return orig_run(script)
        gcode.run_script_from_command = run
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        self.assertEqual(seen[0], ('M104', 1))
        p = coord.get_status(0.)['progress']
        self.assertEqual((p['flow'], p['step'], p['total'], p['key']),
                         ('esteps', 2, 5, 'mark_filament'))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.get_status(0.)['progress']['step'], 3)
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '95'}))
        self.assertEqual(coord.get_status(0.)['progress']['step'], 4)
        coord.cmd_esteps_confirm(fake.FakeGCmd({}))
        st = coord.get_status(0.)
        self.assertEqual(st['progress']['label'], 'Saving (Klipper restarts)')
        self.assertTrue(st['last_result']['ok'])
        self.assertEqual(st['last_result']['summary'],
                         ['Rotation distance 7.1250 (was 7.5000)'])
        self.assertIsNotNone(st['history']['esteps']['done_at'])

    def test_esteps_implausible_measurement_is_a_failed_result(self):
        printer, gcode, coord = _build_esteps()
        coord.cmd_esteps_calibrate(fake.FakeGCmd({}))
        coord.cmd_esteps_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        with self.assertRaises(fake.CommandError):
            coord.cmd_esteps_calibrate(fake.FakeGCmd({'MEASURED': '10'}))
        st = coord.get_status(0.)
        self.assertIsNone(st['progress'])
        self.assertEqual(st['last_result']['error_step'],
                         'Measure and enter the length')
        self.assertIsNone(st['history']['esteps']['done_at'])

    def test_input_shaper_progress_and_result_after_restart(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, True)
        overrides = {'input_shaper_journal_path': os.path.join(tmp, 'is.json'),
                     'journal_path': os.path.join(tmp, 'ac.json')}
        printer, gcode, coord, shaper = _build_input_shaper_calibrate(
            config_overrides=dict(overrides))
        seen = []
        orig_run = gcode.run_script_from_command

        def run(script):
            seen.append((script.split()[0],
                         coord.get_status(0.)['progress']['step']))
            return orig_run(script)
        gcode.run_script_from_command = run
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({}))
        self.assertEqual(coord.get_status(0.)['progress']['step'], 2)
        coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(coord.get_status(0.)['progress']['step'], 4)
        with self.assertRaises(RestartTriggered):
            coord.cmd_input_shaper_calibrate(fake.FakeGCmd({'CONTINUE': '1'}))
        self.assertEqual(seen, [('G28', 1), ('SHAPER_CALIBRATE', 3),
                                ('SHAPER_CALIBRATE', 5), ('SAVE_CONFIG', 6)])
        # restart: the new process verifies and publishes
        printer2, gcode2, coord2, shaper2 = _build_input_shaper_calibrate(
            config_overrides=dict(overrides))
        shaper2.x.params.shaper_type, shaper2.x.params.shaper_freq = 'mzv', 45.3
        shaper2.y.params.shaper_type, shaper2.y.params.shaper_freq = 'ei', 38.7
        printer2.send_event('klippy:ready')
        st = coord2.get_status(0.)
        self.assertEqual(st['last_result']['flow'], 'input_shaper')
        self.assertTrue(st['last_result']['ok'])
        self.assertEqual(st['last_result']['summary'],
                         ['X: mzv 45.3 Hz', 'Y: ei 38.7 Hz'])
        self.assertEqual(st['history']['input_shaper']['summary'],
                         'X: mzv 45.3 Hz; Y: ei 38.7 Hz')
