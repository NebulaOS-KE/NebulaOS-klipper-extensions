# NebulaOS remembered on/off switch on a virtual [output_pin] (2026-12-07)
#
# Shared by the "Before every print" printer settings (nebulaos_bed_soak,
# nebulaos_precise_mesh): an [output_pin] on a virtual pin is the switch that
# Mainsail and the screen both show and flip with SET_PIN, so they always
# agree. Upstream output_pin forgets its value at every Klipper start; a
# RememberedSwitch keeps it in one small JSON file ({"enabled": true|false}):
#
#   - SET_PIN is wrapped at klippy:ready: after the upstream command ran, a
#     change of THIS pin is saved. Several switches chain their wrappers
#     (each one calls the SET_PIN handler it found);
#   - at klippy:ready a saved "on" is applied again with SET_PIN.
#
# Same rules as nebulaos_z_adjust: the file is written atomically (tmp in the
# same directory + fsync + rename + directory fsync), never with Klipper's
# save_variables (which rewrites in place and refuses to start Klipper on a
# half-written file); an unreadable file is "off" plus a console warning,
# never a config error - Klipper must always start. A failed save leaves the
# switch set live and says so; it never fails the SET_PIN.
#
# A helper module, not a config section: the switches load it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import json
import logging
import os

from . import nebulaos_calibration_journal as journal

KEY = 'enabled'


def read_enabled(path):
    """(enabled, warning). A missing file is off without a warning; anything
    unreadable or malformed is off WITH a warning. Never raises."""
    try:
        with open(path) as handle:
            data = json.load(handle)
    except (IOError, OSError) as e:
        if not os.path.exists(path):
            return False, ''
        return False, "cannot read %s (%s)" % (path, e)
    except Exception as e:
        return False, "%s is not valid JSON (%s)" % (path, e.__class__.__name__)
    value = data.get(KEY) if isinstance(data, dict) else None
    if not isinstance(value, bool):
        return False, "%s has no true/false '%s'" % (path, KEY)
    return value, ''


def write_enabled(path, enabled):
    """Atomic: tmp in the same directory + fsync + os.replace + dir fsync."""
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    journal.atomic_write_json(path + ".tmp", path, {KEY: bool(enabled)})


class RememberedSwitch:
    """label: what the console messages call the switch ("Bed warp soak").
    log_name: the logging prefix (the config section name)."""

    def __init__(self, config, label, log_name, default_pin, default_path):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.label = label
        self.log_name = log_name
        self.pin = config.get('pin', default_pin)
        self.path = config.get('filename', default_path)
        self.enabled, self.error = read_enabled(self.path)
        if self.error:
            logging.warning("%s: %s - using off", self.log_name, self.error)
        self._prev_set_pin = None
        self.printer.register_event_handler("klippy:ready", self._handle_ready)

    def get_status(self, eventtime):
        return {'enabled': self.enabled, 'error': self.error}

    def is_on(self, eventtime=None):
        """The live switch (what the screen and Mainsail show), which is the
        saved value unless a save failed. Off when the pin is missing."""
        pin = self.printer.lookup_object('output_pin ' + self.pin, None)
        if pin is None:
            return False
        if eventtime is None:
            eventtime = self.reactor.monotonic()
        try:
            return float(pin.get_status(eventtime).get('value', 0.)) >= 0.5
        except Exception:
            logging.exception("%s: reading the switch", self.log_name)
            return False

    def _handle_ready(self):
        self._wrap_set_pin()
        self.reactor.register_callback(self._apply_at_ready)

    def _wrap_set_pin(self):
        if self._prev_set_pin is not None:
            return
        try:
            prev = self.gcode.register_command('SET_PIN', None)
        except Exception:
            logging.exception("%s: SET_PIN lookup", self.log_name)
            return
        if prev is None:
            return
        self._prev_set_pin = prev
        self.gcode.register_command(
            'SET_PIN', self._cmd_set_pin,
            desc="Set the value of an output pin (the 'Before every print' "
                 "switches are remembered across Klipper restarts)")

    def _cmd_set_pin(self, gcmd):
        self._prev_set_pin(gcmd)
        if gcmd.get('PIN', '') != self.pin:
            return
        enabled = gcmd.get_float('VALUE', 0.) >= 0.5
        if enabled == self.enabled and not self.error:
            return
        try:
            write_enabled(self.path, enabled)
        except (IOError, OSError) as e:
            self.error = "could not save %s: %s" % (self.path, e)
            logging.exception("%s: save failed", self.log_name)
            gcmd.respond_info("!! %s switched %s but NOT saved - %s"
                              % (self.label, "on" if enabled else "off",
                                 self.error))
            return
        self.enabled = enabled
        self.error = ''
        logging.info("%s: switch %s (saved)", self.log_name,
                     "on" if enabled else "off")

    def _apply_at_ready(self, eventtime):
        if self.error:
            self.gcode.respond_info(
                "!! %s: %s - switch is off" % (self.label, self.error))
        if not self.enabled:
            return
        try:
            self.gcode.run_script("SET_PIN PIN=%s VALUE=1" % (self.pin,))
        except Exception as e:
            self.error = "could not switch it on again: %s" % (e,)
            logging.exception("%s: apply at ready failed", self.log_name)
            self.gcode.respond_info("!! %s: %s" % (self.label, self.error))
