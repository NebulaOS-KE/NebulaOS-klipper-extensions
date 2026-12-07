# NebulaOS bed warp soak switch, remembered (Run 21, 2026-10-28)
#
# [output_pin Bed_Warp_Stabilisation] (firmware print.cfg) is the switch
# START_PRINT reads when the slicer passes no BED_SOAK: on = soak the bed
# before every print, off = never (BED_SOAK=1/0 from the slicer still wins
# for that one print). Mainsail and the screen (Settings > Printer > Print
# start) both flip it with SET_PIN. This module remembers it across Klipper
# restarts; the mechanism is nebulaos_remembered_switch (2026-12-07, shared
# with nebulaos_precise_mesh), the file and status are unchanged.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

from . import nebulaos_calibration_journal as journal
from . import nebulaos_remembered_switch as switch

KEY = switch.KEY
DEFAULT_PIN = 'Bed_Warp_Stabilisation'
DEFAULT_PATH = journal.DEFAULT_JOURNAL_DIR + "/bed_soak.json"

read_enabled = switch.read_enabled
write_enabled = switch.write_enabled


class NebulaOSBedSoak(switch.RememberedSwitch):
    def __init__(self, config):
        super().__init__(config, "Bed warp soak", "nebulaos_bed_soak",
                         DEFAULT_PIN, DEFAULT_PATH)


def load_config(config):
    return NebulaOSBedSoak(config)
