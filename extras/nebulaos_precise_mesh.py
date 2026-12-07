# NebulaOS "Precise bed mesh" printer setting (#37, 2026-12-07)
#
# [output_pin Precise_Bed_Mesh] (firmware print.cfg) is the switch; Mainsail
# and the screen (Settings > Printer > Print start) both flip it with
# SET_PIN, and it is remembered across Klipper restarts like the bed soak
# switch (nebulaos_remembered_switch, file precise_bed_mesh.json).
#
# On = every mesh point is tapped twice and the taps are averaged; when the
# taps differ by more than samples_tolerance the point is probed again, up to
# samples_tolerance_retries times, after which upstream Klipper stops the
# mesh ("Probe samples exceed samples_tolerance") - a print then stops before
# it starts. These are pristine upstream BED_MESH_CALIBRATE probe parameters
# (probe.py get_probe_params); nothing in Klipper is changed.
#
# The extra parameters live here, once, for every user of the switch:
#   - START_PRINT (_START_PRINT_BED_MESH) appends
#     printer.nebulaos_precise_mesh.probe_args, or nothing when it is off;
#     START_PRINT PRECISE_MESH=1/0 from the slicer overrides the switch for
#     one print and uses printer.nebulaos_precise_mesh.precise_args;
#   - Auto Calibration's full mesh (nebulaos_calibration) asks probe_args().
#
# Options (all optional):
#   pin: Precise_Bed_Mesh
#   filename: <journal dir>/precise_bed_mesh.json
#   samples: 2
#   samples_tolerance: 0.05
#   samples_tolerance_retries: 2
#
# This file may be distributed under the terms of the GNU GPLv3 license.

from . import nebulaos_calibration_journal as journal
from . import nebulaos_remembered_switch as switch

DEFAULT_PIN = 'Precise_Bed_Mesh'
DEFAULT_PATH = journal.DEFAULT_JOURNAL_DIR + "/precise_bed_mesh.json"


class NebulaOSPreciseMesh(switch.RememberedSwitch):
    def __init__(self, config):
        super().__init__(config, "Precise bed mesh", "nebulaos_precise_mesh",
                         DEFAULT_PIN, DEFAULT_PATH)
        self.samples = config.getint('samples', 2, minval=2)
        self.tolerance = config.getfloat('samples_tolerance', 0.05,
                                         above=0., maxval=1.)
        self.retries = config.getint('samples_tolerance_retries', 2,
                                     minval=0, maxval=10)
        self.precise_args = (
            "SAMPLES=%d SAMPLES_RESULT=average SAMPLES_TOLERANCE=%.3f "
            "SAMPLES_TOLERANCE_RETRIES=%d"
            % (self.samples, self.tolerance, self.retries))

    def probe_args(self, eventtime=None):
        """The BED_MESH_CALIBRATE parameters for the switch as it is now:
        precise_args when on, '' when off."""
        return self.precise_args if self.is_on(eventtime) else ''

    def get_status(self, eventtime):
        status = super().get_status(eventtime)
        status['precise_args'] = self.precise_args
        status['probe_args'] = self.probe_args(eventtime)
        return status


def load_config(config):
    return NebulaOSPreciseMesh(config)
