#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#     "pyserial>=3.5",
# ]
# ///
"""
Ramp controller: RadioMaster Pocket (ExpressLRS) -> two VESCs + Teensy actuator board.

Hardware layout
---------------
  Jetson --USB--> back VESC --CAN--> front VESC      (set by USB_MOTOR / --usb-motor)
  Jetson --USB--> Teensy (actuators, U/D/L/R)
  Jetson --USB--> serial adapter --> ExpressLRS receiver (CRSF, 420000 baud)

The CAN-only VESC is commanded through the USB one (COMM_FORWARD_CAN), so it
only needs the one CAN link between the two VESCs.

Autodetection (on startup)
--------------------------
  * VESC:     probes USB serial ports for a VESC (asks for its firmware version)
  * CAN VESC: asks the USB VESC to ping its CAN bus and uses the VESC it finds
  * Teensy:   USB vendor ID 0x16C0 (PJRC), else the one leftover serial port
  * Radio:    the one USB serial adapter that is neither a VESC nor a Teensy
Any of these can be forced with command-line options. Use --detect to just
print what was found and exit.

How the control works
---------------------
* The radio thread ONLY records where the sticks and switches are.
* A control loop runs at CONTROL_HZ and every tick computes the target speed,
  ramps toward it, and sends it to both VESCs (a steady stream, so the VESC's
  own timeout acts as a watchdog if this script dies).
* The right stick drives: up / down is forwards / backwards (proportional),
  left / right steers.
* The left stick's up / down (the one that stays where it is put) sets the top
  speed: what a full push of the right stick gives, from SPEED_MIN_ERPM at the
  bottom to SPEED_MAX_ERPM (about 8 mph) at the top. Backwards is never faster
  than REVERSE_MAX_ERPM. Its left / right lowers / raises the jack.
* The cruise switch (channel 6) drives forwards at the top speed for as long
  as it is on and the right stick is centred, so the self-steering can be
  left to steer. Moving the stick takes over; off, or letting go of the arm
  switch, stops. It has to be off to arm.
* The arm switch (channel 5) is a dead-man switch. Letting go of it stops
  everything immediately. Put a momentary switch on it (SE on the Pocket).
The channel numbers are RC_CH_* below; --radio-monitor shows what arrives.

Arming and faults
-----------------
Every tick the loop is in one of four states:

  FAULT    something is wrong (listed in the log): receiver unplugged,
           transmitter off or out of range, VESC link/telemetry lost, a VESC
           fault code, Teensy silent.
  REARM    the fault cleared but the arm switch is still held: release it.
  READY    all good, arm switch released.
  ARMED    arm switch held. Only reachable from READY, and only if the right
           stick and the jack are centred and the cruise switch is off.

Only ARMED moves anything. The Teensy has its own watchdog (outputs drop if
this script stops talking to it) which is tested at startup, and the VESCs
have theirs (App Settings > General > Timeout -- keep it at 300-500 ms with a
non-zero timeout brake current, on BOTH VESCs).

The loop also sends its full state as JSON over UDP to STATE_ADDR every tick,
for the camera page and the run recorder.

Self-steering
-------------
camera.py can steer (see sidewalk_live.py): when "autosteer" is switched on in
its web page it sends a steering tap (-1, 0, +1) to AUTOSTEER_ADDR after every
state message. The loop uses that tap only when ALL of these hold:
  * ARMED (arm switch held), and a motor is being driven;
  * the stick is not steering: a tap from the driver always wins, and keeps
    the self-steering out for AUTOSTEER_HOLDOFF_S after it is released;
  * the newest message is younger than AUTOSTEER_STALE_S and says it is for
    the state message this loop sent on its last tick or the one before;
  * it has not been tapping the same way for longer than AUTOSTEER_MAX_TAP_S.
Otherwise steering is the stick's, as always. Speed is never touched.

With a skate ramp on top
------------------------
--with-ramp makes the top of the speed lever WITH_RAMP_MAX_ERPM instead of
SPEED_MAX_ERPM, and says so in the state message, so camera.py leaves the rear
camera (which the ramp covers) out of the recording and switches autosteer to
its top-heavy ramp steering profile (steering_model_ramp.json / ramp_params).

Run:  uv run control_steering.py        (or ./control_steering.py after chmod +x)
"""

import argparse
import json
import logging
import os
import queue
import signal
import socket
import struct
import threading
import time
import dataclasses
from dataclasses import dataclass

log = logging.getLogger("ramp")

# =============================================================================
# Configuration
# =============================================================================

MOTORS = ("front", "back")

# Which motor's VESC is plugged into the Jetson's USB. The other one is reached
# over CAN through it. (Front VESC's USB port is damaged, so it's the back one.)
USB_MOTOR = "back"

# Speeds are ERPM (electrical RPM), the same units pyvesc's set_rpm used.
# 12000 ERPM is about 8 mph (3.7 m/s at the fitted 3.05e-4 m/s per ERPM).
MPH_PER_ERPM = 3.05e-4 * 2.237
DRIVE_ERPM = 3100              # "speed" in the state message is the top speed as a multiple of this
SPEED_MIN_ERPM = 600           # full stick with the speed lever at the bottom
SPEED_MAX_ERPM = 12000         # ... and at the top
WITH_RAMP_MAX_ERPM = 6200      # the top of the lever with --with-ramp (about 4 mph)
REVERSE_MAX_ERPM = 6200        # backwards is never faster than this, wherever the lever is
GENTLE_ABOVE_ERPM = 9000       # speeding up towards anything faster than this ...
GENTLE_ERPM_PER_S = 4000       # ... is done this gently (0 to 12000 in 3 s). Slowing down uses RAMP_ERPM_PER_S, as everything does.

# Which radio channel does what (1-based, as the transmitter's mixer numbers them).
# These are the Pocket's defaults (mode 2, AETR). Check with --radio-monitor.
RC_CH_STEER = 1                # right stick left / right
RC_CH_DRIVE = 2                # right stick up / down: up = forwards
RC_CH_SPEED = 3                # left stick up / down (no spring): top speed
RC_CH_JACK = 4                 # left stick left / right: right = jack up
RC_CH_ARM = 5                  # dead-man switch: high = held. ExpressLRS sends channel 5 in every packet.
RC_CH_CRUISE = 6               # cruise switch: high = drive forwards at the top speed (a 3-position switch: only fully up counts)
RC_INVERT = set()              # channels that work backwards, e.g. {2}
STICK_DEADZONE = 0.12          # drive stick: fraction of full travel
RC_ON_AT = 0.5                 # steer / jack: the stick switches them on this far out ...
RC_OFF_AT = 0.35               # ... and off again when it comes back to here

CONTROL_HZ = 50                # VESC App timeout should be ~10x this period (250-500 ms)
RAMP_ERPM_PER_S = 8000         # accel/decel limit; 0..3100 in ~0.4 s. None = no ramp.

# What to send once a motor has ramped down to 0:
#   "rpm"   - hold 0 ERPM actively (what the old script did; regenerates while braking)
#   "coast" - 0 A, motor freewheels (use this on a bench power supply)
#   "brake" - hold BRAKE_CURRENT_A of braking current
STOP_MODE = "rpm"
BRAKE_CURRENT_A = 10.0

TEENSY_FW_VERSION = 3          # must match FW_VERSION in control_steering.ino
TEENSY_HEARTBEAT_TIMEOUT_S = 0.25   # must match HEARTBEAT_TIMEOUT_MS in the firmware

TELEMETRY_STALE_S = 0.5        # VESC / Teensy status older than this is a fault
CONTROLLER_STALE_S = 0.3       # no channels from the receiver for this long = transmitter off or out of range

STATE_ADDR = ("127.0.0.1", 47800)   # loop state goes here as JSON over UDP, every tick

AUTOSTEER_ADDR = ("127.0.0.1", 47801)   # camera.py's steering taps arrive here (UDP JSON)
AUTOSTEER_STALE_S = 0.15       # a tap older than this is not used
AUTOSTEER_MAX_TAP_S = 0.6      # longest it may tap one way without a pause (it plans 0.4 s at most)
AUTOSTEER_HOLDOFF_S = 1.0      # after the driver steers, the self-steering stays out this long

# USB IDs used for autodetection
STM32_VCP = (0x0483, 0x5740)   # most VESCs
PJRC_VID = 0x16C0              # Teensy

# =============================================================================
# VESC serial protocol
# =============================================================================

COMM_FW_VERSION = 0
COMM_GET_VALUES = 4
COMM_SET_DUTY = 5
COMM_SET_CURRENT = 6
COMM_SET_CURRENT_BRAKE = 7
COMM_SET_RPM = 8
COMM_FORWARD_CAN = 34
COMM_PING_CAN = 62

FAULTS = {0: "none", 1: "over voltage", 2: "under voltage", 3: "DRV", 4: "abs over current",
          5: "FET over temp", 6: "motor over temp"}


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode_packet(payload):
    n = len(payload)
    head = bytes([2, n]) if n <= 255 else bytes([3, n >> 8, n & 0xFF])
    return head + payload + struct.pack(">H", crc16(payload)) + b"\x03"


class PacketParser:
    """Turns a byte stream into VESC packet payloads, resyncing on garbage."""

    MAX_LEN = 2048

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            # drop bytes until a start byte
            i = 0
            while i < len(self.buf) and self.buf[i] not in (2, 3):
                i += 1
            del self.buf[:i]
            if len(self.buf) < 2:
                break
            if self.buf[0] == 2:
                hl, n = 2, self.buf[1]
            else:
                if len(self.buf) < 3:
                    break
                hl, n = 3, (self.buf[1] << 8) | self.buf[2]
                if n > self.MAX_LEN:
                    del self.buf[0]
                    continue
            total = hl + n + 3
            if len(self.buf) < total:
                break
            payload = bytes(self.buf[hl:hl + n])
            crc = (self.buf[hl + n] << 8) | self.buf[hl + n + 1]
            if self.buf[total - 1] == 3 and crc16(payload) == crc:
                out.append(payload)
                del self.buf[:total]
            else:
                del self.buf[0]   # false start byte; resync
        return out


VALUES_FMT = ">hhiiiihihiiiiiiBiB"   # COMM_GET_VALUES layout (fw 3.x and later)
VALUES_LEN = struct.calcsize(VALUES_FMT)


def parse_values(payload):
    body = payload[1:]
    if len(body) < VALUES_LEN:
        return None
    f = struct.unpack(VALUES_FMT, body[:VALUES_LEN])
    return {
        "temp_fet": f[0] / 10, "temp_motor": f[1] / 10,
        "current_motor": f[2] / 100, "current_in": f[3] / 100,
        "duty": f[6] / 1000, "erpm": f[7], "v_in": f[8] / 10,
        "tach": f[13], "tach_abs": f[14],
        "fault": f[15], "vesc_id": f[17],
    }


class VescUsb:
    """
    A VESC on USB serial, plus the VESCs behind it on CAN.
    can_id=None means the USB-connected VESC itself.
    Reconnects automatically (by USB serial number) if the link drops.
    """

    def __init__(self, path, usb_serial=None):
        import serial
        self._serial_mod = serial
        self.path = path
        self.usb_serial = usb_serial
        self.ser = None
        self._lock = threading.RLock()
        self._parser = PacketParser()
        self._replies = queue.Queue()
        self._last_open_try = 0.0
        self._last_err_log = 0.0
        self.reconnects = 0          # bumps every time the link comes back
        self.values = {}             # vesc_id -> (t, values dict)
        self._stop = threading.Event()
        self._open()
        self._reader = threading.Thread(target=self._read_loop, daemon=True, name="vesc-rx")
        self._reader.start()

    # --- connection handling ---------------------------------------------------
    def _resolve_path(self):
        if not self.usb_serial:
            return self.path
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.serial_number == self.usb_serial:
                return p.device
        return self.path

    def _open(self):
        self.path = self._resolve_path()
        self.ser = self._serial_mod.Serial(self.path, 115200, timeout=0.05, write_timeout=0.05)
        self.ser.reset_input_buffer()

    def _mark_broken(self, err):
        with self._lock:
            if self.ser is not None:
                log.error("VESC USB link lost (%s) -- motors will stop", err)
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def _ensure_open(self):
        if self.ser is not None:
            return True
        now = time.monotonic()
        if now - self._last_open_try < 1.0:
            return False
        self._last_open_try = now
        try:
            self._open()
        except Exception:
            return False
        self.reconnects += 1
        log.warning("VESC USB link restored on %s (re-arm to continue)", self.path)
        return True

    def _read_loop(self):
        while not self._stop.is_set():
            ser = self.ser
            if ser is None:
                time.sleep(0.1)
                continue
            try:
                data = ser.read(256)
            except Exception as e:
                self._mark_broken(e)
                continue
            if not data:
                continue
            for payload in self._parser.feed(data):
                if payload and payload[0] == COMM_GET_VALUES:
                    v = parse_values(payload)
                    if v:
                        self.values[v["vesc_id"]] = (time.monotonic(), v)
                else:
                    self._replies.put(payload)

    def _write(self, payload):
        with self._lock:
            if not self._ensure_open():
                return False
            try:
                self.ser.write(encode_packet(payload))
                return True
            except Exception as e:
                self._mark_broken(e)
                return False

    def close(self):
        self._stop.set()
        with self._lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

    @property
    def connected(self):
        return self.ser is not None

    # --- commands ----------------------------------------------------------------
    @staticmethod
    def _wrap(can_id, payload):
        if can_id is None:
            return payload
        return bytes([COMM_FORWARD_CAN, can_id & 0xFF]) + payload

    def _cmd_i32(self, can_id, cmd, value):
        self._write(self._wrap(can_id, struct.pack(">Bi", cmd, int(round(value)))))

    def set_rpm(self, can_id, erpm):
        self._cmd_i32(can_id, COMM_SET_RPM, erpm)

    def set_duty(self, can_id, duty):
        self._cmd_i32(can_id, COMM_SET_DUTY, duty * 100_000)

    def set_current(self, can_id, amps):
        self._cmd_i32(can_id, COMM_SET_CURRENT, amps * 1000)

    def set_brake_current(self, can_id, amps):
        self._cmd_i32(can_id, COMM_SET_CURRENT_BRAKE, amps * 1000)

    def request_values(self, can_id):
        self._write(self._wrap(can_id, bytes([COMM_GET_VALUES])))

    # --- queries (used at startup, before the control loop runs) -----------------
    def _query(self, payload, expect, timeout):
        while not self._replies.empty():
            self._replies.get_nowait()
        if not self._write(payload):
            return None
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            try:
                reply = self._replies.get(timeout=remaining)
            except queue.Empty:
                return None
            if reply and reply[0] == expect:
                return reply

    def fw_version(self, can_id=None, timeout=0.5):
        r = self._query(self._wrap(can_id, bytes([COMM_FW_VERSION])), COMM_FW_VERSION, timeout)
        if not r or len(r) < 3:
            return None
        name = r[3:].split(b"\0", 1)[0].decode(errors="replace") if len(r) > 3 else ""
        return {"major": r[1], "minor": r[2], "hw": name}

    def ping_can(self, timeout=5.0):
        """CAN IDs of every VESC the USB one can see on its CAN bus."""
        r = self._query(bytes([COMM_PING_CAN]), COMM_PING_CAN, timeout)
        return list(r[1:]) if r else None


class FakeVesc:
    """Logs commands instead of sending them (--dry-run)."""

    connected = True

    reconnects = 0

    def __init__(self):
        self.values = {}

    def _log(self, what, can_id, v):
        log.debug("VESC %s %s %.1f", "usb" if can_id is None else f"can{can_id}", what, v)

    def set_rpm(self, c, v):           self._log("rpm", c, v)
    def set_duty(self, c, v):          self._log("duty", c, v)
    def set_current(self, c, v):       self._log("current", c, v)
    def set_brake_current(self, c, v): self._log("brake", c, v)
    def close(self):                   pass

    def request_values(self, c):
        vid = 0 if c is None else c
        self.values[vid] = (time.monotonic(), {
            "temp_fet": 0.0, "temp_motor": 0.0, "current_motor": 0.0, "current_in": 0.0,
            "duty": 0.0, "erpm": 0, "v_in": 0.0, "tach": 0, "tach_abs": 0, "fault": 0, "vesc_id": vid})

# =============================================================================
# Teensy actuator board (protocol described in control_steering.ino)
# =============================================================================

TEENSY_CMD, TEENSY_STATUS, TEENSY_STATUS_LEN = 0xA5, 0x5A, 8


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_teensy_cmd(steer, jack, seq):
    body = struct.pack("<bbBB", steer, jack, seq & 0xFF, 0)
    return bytes([TEENSY_CMD]) + body + bytes([crc8(body)])


def parse_teensy_status(buf):
    """Consumes complete status packets from a bytearray; returns the newest, or None."""
    latest = None
    n = TEENSY_STATUS_LEN
    while len(buf) >= n:
        if buf[0] == TEENSY_STATUS and crc8(buf[1:n - 1]) == buf[n - 1]:
            version, steer, jack, flags, seq, trips = struct.unpack("<BbbBBB", buf[1:n - 1])
            latest = {"version": version, "steer": steer, "jack": jack, "seq": seq,
                      "timed_out": bool(flags & 1), "steer_capped": bool(flags & 2),
                      "jack_capped": bool(flags & 4), "jack_at_top": bool(flags & 8),
                      "jack_at_bottom": bool(flags & 16), "wd_trips": trips}
            del buf[:n]
        else:
            del buf[0]
    return latest


class Teensy:
    """
    send() must be called every control tick: the stream is the board's
    heartbeat. Never blocks for long; reopens the port if the link drops.
    """

    def __init__(self, port):
        import serial
        self._serial_mod = serial
        self.port = port
        self.ser = None
        self.status = None           # newest status dict from the board
        self._status_at = 0.0
        self._seq = 0
        self._lock = threading.Lock()
        self._last_open_try = 0.0
        self._stop = threading.Event()
        self._open()
        threading.Thread(target=self._read_loop, daemon=True, name="teensy-rx").start()

    def _open(self):
        if not os.path.exists(self.port):       # the port name can change after a replug
            pjrc = [p.device for p in serial_ports() if p.vid == PJRC_VID]
            if pjrc:
                self.port = pjrc[0]
        self.ser = self._serial_mod.Serial(self.port, 115200, timeout=0.05, write_timeout=0.05)

    def _drop(self, err):
        with self._lock:
            if self.ser is not None:
                log.error("Teensy link lost (%s)", err)
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def _read_loop(self):
        buf = bytearray()
        while not self._stop.is_set():
            ser = self.ser
            if ser is None:
                time.sleep(0.1)
                continue
            try:
                data = ser.read(64)
            except Exception as e:
                self._drop(e)
                continue
            if data:
                buf += data
                st = parse_teensy_status(buf)
                if st:
                    for key in ("jack_at_top", "jack_at_bottom"):
                        if st[key] != (self.status or {}).get(key, False):
                            log.info("Teensy %s: %s", key, st[key])
                    self.status, self._status_at = st, time.monotonic()

    def send(self, steer, jack):
        if self.ser is None:
            now = time.monotonic()
            if now - self._last_open_try < 1.0:
                return
            self._last_open_try = now
            try:
                self._open()
            except Exception:
                return
            log.warning("Teensy link restored on %s", self.port)
        self._seq += 1
        try:
            self.ser.write(encode_teensy_cmd(steer, jack, self._seq))
        except Exception as e:
            self._drop(e)

    def fresh(self):
        return self.status is not None and time.monotonic() - self._status_at < TELEMETRY_STALE_S

    def selftest(self):
        """
        Checks the firmware version and that the board's watchdog really trips
        when the heartbeat stops. Commands only "off". Returns None if OK,
        otherwise a description of the problem.
        """
        def heartbeat(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                self.send(0, 0)
                time.sleep(0.02)

        heartbeat(0.3)
        if not self.fresh():
            return (f"no status packets from the Teensy -- is firmware v{TEENSY_FW_VERSION} "
                    "(control_steering/control_steering.ino) flashed?")
        st = self.status
        if st["version"] != TEENSY_FW_VERSION:
            return f"Teensy firmware is v{st['version']}, this script needs v{TEENSY_FW_VERSION}"
        if st["timed_out"]:
            return "Teensy is not acknowledging the heartbeat"
        time.sleep(TEENSY_HEARTBEAT_TIMEOUT_S + 0.15)      # go silent: the watchdog must trip
        st = self.status
        if not self.fresh():
            return "Teensy stopped sending status during the watchdog test"
        if not st["timed_out"] or st["steer"] or st["jack"]:
            return "Teensy watchdog did not trip when the heartbeat stopped"
        heartbeat(0.15)
        if self.status["timed_out"]:
            return "Teensy did not recover after the watchdog test"
        return None

    def close(self):
        self._stop.set()
        with self._lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None


class NullTeensy:
    """Stands in when there is no board (--no-teensy, --dry-run)."""

    def __init__(self):
        self.status = None
        self._sent = (0, 0)

    def send(self, steer, jack):
        if (steer, jack) != self._sent:
            log.info("Teensy steer=%+d jack=%+d", steer, jack)
            self._sent = (steer, jack)

    def fresh(self):
        return True

    def selftest(self):
        return None

    def close(self):
        pass


# =============================================================================
# Autodetection
# =============================================================================


def serial_ports():
    from serial.tools import list_ports
    return [p for p in list_ports.comports()
            if p.device.startswith(("/dev/ttyACM", "/dev/ttyUSB"))]


def describe(p):
    vid = f"{p.vid:04x}:{p.pid:04x}" if p.vid is not None else "?:?"
    return f"{p.device} [{vid}] {p.product or ''}".strip()


def find_vesc(ports, forced=None):
    """Returns (VescUsb, fw, port) for the first port that answers like a VESC."""
    if forced:
        candidates = [p for p in ports if p.device == forced] or [_FakePort(forced)]
    else:
        # likely VESCs first, never probe a Teensy
        candidates = sorted((p for p in ports if p.vid != PJRC_VID),
                            key=lambda p: (p.vid, p.pid) != STM32_VCP)
    for p in candidates:
        likely = forced or (p.vid, p.pid) == STM32_VCP
        try:
            v = VescUsb(p.device, usb_serial=getattr(p, "serial_number", None))
        except Exception as e:
            (log.error if likely else log.debug)("can't open %s: %s", p.device, e)
            if likely and "ermission" in str(e):
                log.error("  -> add yourself to the dialout group: sudo usermod -aG dialout $USER "
                          "(then log out and back in)")
            continue
        fw = None
        for attempt in range(3):            # the VESC can miss the first packet after the port opens
            fw = v.fw_version(timeout=1.0)
            if fw:
                break
        if fw:
            return v, fw, p
        if likely:
            log.error("%s opened but didn't answer as a VESC. Is VESC Tool or another script "
                      "connected to it? Is ModemManager running (systemctl status ModemManager)?",
                      p.device)
        v.close()
    return None, None, None


def find_teensy(ports, vesc_port, forced=None):
    if forced:
        return forced
    pjrc = [p for p in ports if p.vid == PJRC_VID]
    if pjrc:
        return pjrc[0].device
    leftovers = [p for p in ports if vesc_port is None or p.device != vesc_port.device]
    if len(leftovers) == 1:
        return leftovers[0].device
    return None


def find_can_id(vesc, forced=None):
    ids = vesc.ping_can()
    if ids is None:
        log.warning("CAN ping got no reply (old VESC firmware?)")
        ids = []
    log.info("VESCs on CAN behind the USB one: %s", ids or "none")
    if forced is not None:
        if forced not in ids:
            log.warning("CAN id %d didn't answer the ping; using it anyway", forced)
        return forced
    if not ids:
        return None
    if len(ids) > 1:
        log.warning("several VESCs on CAN %s; using %d (override with --can-id)",
                    ids, ids[0])
    return ids[0]


class _FakePort:
    def __init__(self, device):
        self.device, self.vid, self.pid, self.product, self.serial_number = device, None, None, "", None

# =============================================================================
# Shared input state
# =============================================================================


@dataclass
class Inputs:
    connected: bool = False                    # the receiver's serial port is open
    safety: bool = False                       # arm switch held
    stick: float = 0.0                         # -1..1 after deadzone, + = forward
    vertical: int = 0                          # jack: +1 up, -1 down
    horizontal: int = 0                        # steering: +1 right, -1 left
    steer_raw: float = 0.0                     # the steer channel itself, -1..1, + = right (horizontal is this past RC_ON_AT)
    cruise: bool = False                       # cruise switch on
    speed: float = SPEED_MIN_ERPM / DRIVE_ERPM # top speed (speed lever), as a multiple of DRIVE_ERPM


class SharedInputs:
    def __init__(self):
        self._lock = threading.Lock()
        self._s = Inputs()

    def update(self, fn):
        with self._lock:
            fn(self._s)

    def snapshot(self):
        with self._lock:
            s = self._s
            return dataclasses.replace(s)


def apply_deadzone(x):
    """Stick position -1..1 -> -1..1 with the deadzone cut out."""
    x = max(-1.0, min(1.0, x))
    if abs(x) < STICK_DEADZONE:
        return 0.0
    mag = (abs(x) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE)
    return mag if x > 0 else -mag

# =============================================================================
# Control logic
# =============================================================================


def is_neutral(s):
    return not (s.stick or s.vertical or s.horizontal or s.cruise)


def compute_targets(s):
    """What the inputs ask for while armed: ({motor: erpm}, steer, jack)."""
    top = s.speed * DRIVE_ERPM
    stick = s.stick or (1.0 if s.cruise else 0.0)       # the stick wins over the cruise switch
    erpm = max(-min(top, REVERSE_MAX_ERPM), stick * top)
    return {m: erpm for m in MOTORS}, s.horizontal, s.vertical     # steer: +1 right; jack: +1 up


def ramp_step(commanded, target, max_delta):
    """The most a command may change in one tick: less while speeding up towards something fast."""
    if abs(target) > GENTLE_ABOVE_ERPM and abs(target) > abs(commanded) and target * commanded >= 0:
        gentle = GENTLE_ERPM_PER_S / CONTROL_HZ
        return gentle if max_delta is None else min(gentle, max_delta)
    return max_delta


def step_toward(current, target, max_delta):
    if max_delta is None:
        return target
    if target > current:
        return min(target, current + max_delta)
    return max(target, current - max_delta)


class AutosteerIn(threading.Thread):
    """Receives camera.py's steering taps. tap(...) is what the loop may use this tick: -1, 0, +1, or None."""

    def __init__(self):
        super().__init__(daemon=True, name="autosteer")
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(AUTOSTEER_ADDR)
        self._lock = threading.Lock()
        self._msg = (0, -1, -1e9)       # steer, the state message it answers, when it arrived
        self._same = (0, 0.0)           # the direction being tapped, and since when
        self._capped = False

    def run(self):
        while True:
            try:
                m = json.loads(self._sock.recv(4096))
                steer, seq = m["steer"], m["seq"]
            except (OSError, ValueError, KeyError, TypeError):
                continue
            if steer in (-1, 0, 1) and isinstance(seq, int):
                with self._lock:
                    self._msg = (steer, seq, time.monotonic())

    def tap(self, seq):
        """seq: the number of the state message sent on the last tick."""
        now = time.monotonic()
        with self._lock:
            steer, answers, at = self._msg
        if now - at > AUTOSTEER_STALE_S or not seq - 1 <= answers <= seq:
            self._same, self._capped = (0, now), False
            return None
        if steer != self._same[0]:
            self._same, self._capped = (steer, now), False
        elif steer and now - self._same[1] > AUTOSTEER_MAX_TAP_S:
            if not self._capped:
                log.warning("self-steering tapped one way for over %.1f s: cut short", AUTOSTEER_MAX_TAP_S)
            self._capped = True
        return 0 if self._capped else steer


class ControlLoop(threading.Thread):
    def __init__(self, inputs, vesc, teensy, can_ids, radio=None, checks=True, telemetry=False, with_ramp=False):
        """can_ids: {motor: None for the USB VESC, or its CAN id}. Motors not in it are skipped."""
        super().__init__(daemon=True, name="control")
        self.inputs = inputs
        self.vesc = vesc
        self.teensy = teensy
        self.can_ids = can_ids
        self.radio = radio
        self.checks = checks
        self.telemetry = telemetry
        self.with_ramp = with_ramp   # goes out in the state message: camera.py leaves the rear camera out of the recording
        self.stop_event = threading.Event()
        self.commanded = {m: 0.0 for m in MOTORS}
        self._ready = False          # no faults and the arm switch has been seen released
        self._armed = False
        self._last_report = None
        self._seen_reconnects = vesc.reconnects
        self._last_telemetry = 0.0
        self._tick_n = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self._seq = 0                # number of the last state message sent
        self._auto_on = False        # the self-steering had the steering on the last tick
        self._manual_at = -1e9       # when the driver last steered
        try:
            self.autosteer = AutosteerIn()
            self.autosteer.start()
        except OSError as e:
            self.autosteer = None
            log.warning("self-steering not available (%s)", e)

    def run(self):
        period = 1.0 / CONTROL_HZ
        max_delta = None if RAMP_ERPM_PER_S is None else RAMP_ERPM_PER_S * period
        next_tick = time.monotonic()
        while not self.stop_event.is_set():
            try:
                self.tick(max_delta)
            except Exception:
                log.exception("control tick failed")
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

    def values(self, motor):
        """Fresh telemetry for a motor's VESC, or None."""
        can_id = self.can_ids[motor]
        on_can = {c for c in self.can_ids.values() if c is not None}
        now = time.monotonic()
        for vid, (t, v) in list(self.vesc.values.items()):
            mine = vid == can_id if can_id is not None else vid not in on_can
            if mine and now - t < TELEMETRY_STALE_S:
                return v
        return None

    def faults(self, s):
        out = []
        if not s.connected:
            out.append("radio receiver not connected")
        elif self.radio and self.radio.stale():
            out.append("radio signal lost (transmitter off or out of range)")
        if not self.vesc.connected:
            out.append("VESC USB link down")
        elif self.vesc.reconnects != self._seen_reconnects:
            self._seen_reconnects = self.vesc.reconnects
            out.append("VESC USB link restarted")      # one tick of fault forces a re-arm
        elif self.checks:
            for m in self.can_ids:
                v = self.values(m)
                if v is None:
                    out.append(f"no telemetry from {m} VESC")
                elif v["fault"]:
                    out.append(f"{m} VESC fault: {FAULTS.get(v['fault'], v['fault'])}")
        if self.checks and not self.teensy.fresh():
            out.append("Teensy not responding")
        return out

    def tick(self, max_delta):
        s = self.inputs.snapshot()
        faults = self.faults(s)

        if faults:
            self._ready = self._armed = False
        elif not s.safety:
            self._ready, self._armed = True, False
        elif self._ready and not self._armed and is_neutral(s):
            self._armed = True

        auto = None
        if self._armed:
            state = "ARMED"
            targets, steer, jack = compute_targets(s)
            now = time.monotonic()
            if steer:
                self._manual_at = now
            tap = self.autosteer.tap(self._seq) if self.autosteer else None
            if (tap is not None and now - self._manual_at > AUTOSTEER_HOLDOFF_S
                    and any(targets.values())):
                auto = steer = tap
        else:
            targets, steer, jack = {m: 0 for m in MOTORS}, 0, 0
            if faults:
                state = "FAULT"
            elif not self._ready:
                state = "REARM"
            else:
                state = "READY"

        report = {"FAULT": "FAULT: " + "; ".join(faults),
                  "REARM": "REARM: release the arm switch",
                  "READY": "READY: centre the right stick and the jack, cruise switch off, then hold the arm switch" if s.safety
                           else "READY (hold the arm switch to arm)",
                  "ARMED": "ARMED"}[state]
        if report != self._last_report:
            log.info("%s", report)
            self._last_report = report

        for m, can_id in self.can_ids.items():
            if self._armed:
                self.commanded[m] = step_toward(self.commanded[m], targets[m],
                                                ramp_step(self.commanded[m], targets[m], max_delta))
            else:
                self.commanded[m] = 0.0                    # stop now, no ramp
            self._send_motor(can_id, self.commanded[m])

        if (auto is not None) != self._auto_on:
            self._auto_on = auto is not None
            log.info("steering: %s", "self-steering" if self._auto_on else "stick")
        self.teensy.send(steer, jack)

        # Ask one VESC per tick for its values (each gets polled at CONTROL_HZ / n).
        motors = list(self.can_ids)
        self.vesc.request_values(self.can_ids[motors[self._tick_n % len(motors)]])
        self._tick_n += 1

        self._publish(state, faults, s, steer, jack, auto is not None)

        if self.telemetry and time.monotonic() - self._last_telemetry > 1.0:
            self._last_telemetry = time.monotonic()
            self._print_telemetry()

    def _publish(self, state, faults, s, steer, jack, auto):
        self._seq += 1
        msg = {"t": time.time(), "seq": self._seq, "state": state, "faults": faults,
               "r1": s.safety, "stick": s.stick, "steer_raw": s.steer_raw, "cruise": s.cruise, "speed": s.speed,       # r1: the arm switch (the name the recordings use)
               "radio": self.radio.link if self.radio else None,
               "steer": steer, "jack": jack, "auto": auto,     # auto: this tick's steer is the self-steering's
               "erpm_cmd": {m: self.commanded[m] for m in self.can_ids},
               "vesc": {m: self.values(m) for m in self.can_ids},
               "teensy": self.teensy.status, "with_ramp": self.with_ramp}
        try:
            self._sock.sendto(json.dumps(msg).encode(), STATE_ADDR)
        except OSError:
            pass

    def _send_motor(self, can_id, erpm):
        if erpm != 0:
            self.vesc.set_rpm(can_id, erpm)
        elif STOP_MODE == "coast":
            self.vesc.set_current(can_id, 0)
        elif STOP_MODE == "brake":
            self.vesc.set_brake_current(can_id, BRAKE_CURRENT_A)
        else:
            self.vesc.set_rpm(can_id, 0)

    def _print_telemetry(self):
        now = time.monotonic()
        recent = [v for t, v in self.vesc.values.values() if now - t < 2.5]
        parts = []
        if self.radio and self.radio.link:
            parts.append("radio LQ %(lq)d%% %(rssi)d dBm" % self.radio.link)
        for m in self.can_ids:
            parts.append(f"{m}: cmd {self.commanded[m]:+6.0f}")
        for v in recent:
            fault = FAULTS.get(v["fault"], str(v["fault"]))
            parts.append(f"[id{v['vesc_id']} {v['erpm']:+6d} ERPM {v['current_motor']:+5.1f}A "
                         f"in {v['current_in']:+5.1f}A {v['v_in']:.1f}V {v['temp_fet']:.0f}C "
                         f"fault {fault}]")
        log.info(" ".join(parts))

    def shutdown(self):
        self.stop_event.set()
        if self.is_alive():
            self.join(timeout=1.0)
        for _ in range(5):
            for can_id in self.can_ids.values():
                self.vesc.set_current(can_id, 0)
            time.sleep(0.01)
        for _ in range(3):
            self.teensy.send(0, 0)
            time.sleep(0.01)

# =============================================================================
# Radio (ExpressLRS receiver, CRSF over serial) -> shared inputs
# =============================================================================

CRSF_BAUD = 420000
CRSF_ADDRESSES = (0xC8, 0xEA, 0xEE, 0xEC)      # first byte of a frame: who it is for
CRSF_RC_CHANNELS = 0x16
CRSF_LINK_STATS = 0x14
CRSF_MID, CRSF_HALF = 992, 820                 # channel value at centre, and centre to either end


def crsf_crc(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def parse_crsf(buf):
    """Consumes complete CRSF frames from a bytearray; returns [(type, payload)], resyncing on garbage."""
    out = []
    while len(buf) >= 4:
        n = buf[1]                                # bytes after the length byte: type + payload + crc
        if buf[0] not in CRSF_ADDRESSES or not 2 <= n <= 62:
            del buf[0]
            continue
        if len(buf) < n + 2:
            break
        if crsf_crc(buf[2:n + 1]) != buf[n + 1]:
            del buf[0]                            # false start; resync
            continue
        out.append((buf[2], bytes(buf[3:n + 1])))
        del buf[:n + 2]
    return out


def crsf_channels(payload):
    """The 16 channels of an RC frame, each -1..1 (0 = centre)."""
    bits = int.from_bytes(payload, "little")
    return [max(-1.0, min(1.0, (((bits >> (11 * i)) & 0x7FF) - CRSF_MID) / CRSF_HALF)) for i in range(16)]


def three_way(x, prev):
    """A stick axis as a -1 / 0 / +1 switch. Past RC_ON_AT switches it on; it stays on until back inside RC_OFF_AT."""
    if x > (RC_OFF_AT if prev > 0 else RC_ON_AT):
        return 1
    if x < -(RC_OFF_AT if prev < 0 else RC_ON_AT):
        return -1
    return 0


def find_radio(ports, forced=None):
    """The receiver's serial port: the one USB serial adapter that is neither a VESC nor a Teensy."""
    if forced:
        return next((p for p in ports if p.device == forced), _FakePort(forced))
    others = [p for p in ports if p.vid != PJRC_VID and (p.vid, p.pid) != STM32_VCP]
    return others[0] if len(others) == 1 else None


class Radio(threading.Thread):
    """
    Reads the receiver's CRSF stream and keeps the shared inputs up to date.

    The receiver sends the channels continuously while it hears the
    transmitter, and stops (or reports a link quality of 0, if it is set to
    keep sending its failsafe positions) when it doesn't. Either one is
    stale(): the transmitter is off or out of range.
    """

    def __init__(self, inputs, port, usb_serial=None):
        super().__init__(daemon=True, name="radio")
        import serial
        self._serial_mod = serial
        self.inputs = inputs
        self.port = port
        self.usb_serial = usb_serial
        self.channels = None         # newest channels, -1..1
        self.link = None             # newest link statistics: {"lq": %, "rssi": dBm}
        self._open = False
        self._linked = True          # False while the receiver says its link quality is 0
        self._last = 0.0             # when the last good channels frame arrived
        self._warned = False
        self._steer = self._jack = 0
        self._top = None

    def stale(self):
        """Receiver is there but the transmitter isn't being heard."""
        return self._open and time.monotonic() - self._last > CONTROLLER_STALE_S

    def _resolve(self):
        if self.usb_serial:
            for p in serial_ports():
                if p.serial_number == self.usb_serial:
                    return p.device          # the port name can change after a replug
        return self.port

    def run(self):
        while True:
            try:
                self.port = self._resolve()
                ser = self._serial_mod.Serial(self.port, CRSF_BAUD, timeout=0.2)
            except Exception as e:
                if not self._warned:
                    self._warned = True
                    log.error("can't open the radio receiver on %s: %s", self.port, e)
                time.sleep(1.0)
                continue
            self._warned = False
            try:
                self._read(ser)
            except Exception as e:
                log.error("radio receiver link lost (%s)", e)
            finally:
                self._open = False
                try:
                    ser.close()
                except Exception:
                    pass
                self._disconnected()
            time.sleep(1.0)

    def _read(self, ser):
        ser.reset_input_buffer()
        buf = bytearray()
        self._linked, self._last = True, 0.0        # nothing heard yet
        self._open = True
        self.inputs.update(lambda s: setattr(s, "connected", True))
        hearing = False
        while True:
            buf += ser.read(ser.in_waiting or 1)
            for kind, payload in parse_crsf(buf):
                if kind == CRSF_LINK_STATS and len(payload) >= 3:
                    self.link = {"lq": payload[2], "rssi": -payload[0]}
                    self._linked = payload[2] > 0
                elif kind == CRSF_RC_CHANNELS and len(payload) == 22 and self._linked:
                    self._last = time.monotonic()
                    self._apply(crsf_channels(payload))
            if hearing != (not self.stale()):
                hearing = not hearing
                log.info("radio: %s", "hearing the transmitter" if hearing else "transmitter not heard")

    def _apply(self, ch):
        def axis(n):
            return -ch[n - 1] if n in RC_INVERT else ch[n - 1]

        self.channels = ch
        safety = axis(RC_CH_ARM) > 0
        stick = apply_deadzone(axis(RC_CH_DRIVE))
        steer_raw = axis(RC_CH_STEER)
        self._steer = three_way(steer_raw, self._steer)
        self._jack = three_way(axis(RC_CH_JACK), self._jack)
        cruise = axis(RC_CH_CRUISE) > RC_ON_AT
        lever = (axis(RC_CH_SPEED) + 1) / 2
        top = SPEED_MIN_ERPM + lever * (SPEED_MAX_ERPM - SPEED_MIN_ERPM)
        step = round(lever * 10)
        if step != self._top:
            self._top = step
            log.info("top speed %.0f ERPM (about %.1f mph)", top, top * MPH_PER_ERPM)
        steer, jack = self._steer, self._jack

        def fn(s):
            s.connected = True
            s.safety, s.stick, s.horizontal, s.vertical, s.cruise = safety, stick, steer, jack, cruise
            s.steer_raw = steer_raw
            s.speed = top / DRIVE_ERPM
        self.inputs.update(fn)

    def _disconnected(self):
        def reset(s):
            if s.connected:
                log.warning("radio receiver disconnected")
            s.connected = s.safety = s.cruise = False
            s.stick, s.vertical, s.horizontal, s.steer_raw = 0.0, 0, 0, 0.0
        self.inputs.update(reset)


def radio_monitor(radio):
    """--radio-monitor: print what the receiver is sending until Ctrl-C."""
    names = {RC_CH_STEER: "steer", RC_CH_DRIVE: "drive", RC_CH_SPEED: "speed", RC_CH_JACK: "jack", RC_CH_ARM: "arm",
             RC_CH_CRUISE: "cruise"}
    log.info("channels 1-8 as -100..100 (%s). Ctrl-C to stop.",
             ", ".join(f"ch{n} = {name}" for n, name in sorted(names.items())))
    while True:
        time.sleep(0.25)
        s = radio.inputs.snapshot()
        if radio.channels is None or radio.stale():
            print("  no channels from the receiver (transmitter off, not bound, or the wiring)", flush=True)
            continue
        link = radio.link or {}
        print("  " + " ".join(f"{round(c * 100):+4d}" for c in radio.channels[:8])
              + f"   arm={int(s.safety)} cruise={int(s.cruise)} drive={s.stick:+.2f} steer={s.horizontal:+d} jack={s.vertical:+d}"
              + f" top={s.speed * DRIVE_ERPM:.0f}   LQ {link.get('lq', '?')}% RSSI {link.get('rssi', '?')} dBm", flush=True)

# =============================================================================
# Main
# =============================================================================


def main():
    global SPEED_MAX_ERPM
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vesc-port", help="force the VESC serial port (default: autodetect)")
    ap.add_argument("--usb-motor", choices=MOTORS, default=USB_MOTOR,
                    help=f"which motor's VESC is on USB (default: {USB_MOTOR})")
    ap.add_argument("--can-id", type=int, help="force the CAN-only VESC's id (default: autodetect)")
    ap.add_argument("--usb-only", action="store_true", help="run even if no CAN VESC is found")
    ap.add_argument("--teensy-port", help="force the Teensy serial port (default: autodetect)")
    ap.add_argument("--no-teensy", action="store_true", help="run without the Teensy")
    ap.add_argument("--radio-port",
                    help="force the radio receiver's serial port, e.g. /dev/ttyUSB0 or /dev/ttyTHS1 (default: autodetect)")
    ap.add_argument("--radio-monitor", action="store_true",
                    help="print the channels the receiver is sending, and what they would do, until Ctrl-C. Moves nothing")
    ap.add_argument("--detect", action="store_true", help="print what autodetection finds and exit")
    ap.add_argument("--dry-run", action="store_true", help="no hardware; log commands with -v")
    ap.add_argument("--no-checks", action="store_true",
                    help="skip the Teensy self-test and the VESC/Teensy telemetry checks "
                         "(the controller and VESC-link checks always apply)")
    ap.add_argument("--telemetry", action="store_true", help="print VESC status once a second")
    ap.add_argument("--with-ramp", action="store_true",
                    help=f"a skate ramp is mounted on top: go no faster than {WITH_RAMP_MAX_ERPM} ERPM instead of "
                         f"{SPEED_MAX_ERPM}, tell camera.py not to record the rear camera, and switch autosteer to ramp mode")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s", datefmt="%H:%M:%S")

    if args.with_ramp:
        SPEED_MAX_ERPM = min(SPEED_MAX_ERPM, WITH_RAMP_MAX_ERPM)
        log.info("with ramp: nothing faster than %d ERPM (about %.1f mph), rear camera not recorded",
                 SPEED_MAX_ERPM, SPEED_MAX_ERPM * MPH_PER_ERPM)

    # ---- find hardware ----
    inputs = SharedInputs()
    ports = serial_ports()
    log.info("serial ports: %s", ", ".join(describe(p) for p in ports) or "none")
    rport = find_radio(ports, args.radio_port)
    if not rport:
        raise SystemExit("No radio receiver found (looked for one USB serial adapter that is not a VESC "
                         "or a Teensy). Pass --radio-port.")
    log.info("radio receiver: %s", describe(rport))
    ports = [p for p in ports if p.device != rport.device]      # nothing else gets probed on the receiver's port
    radio = Radio(inputs, rport.device, usb_serial=rport.serial_number)
    radio.start()
    if args.radio_monitor:
        try:
            radio_monitor(radio)
        except KeyboardInterrupt:
            return

    usb_motor = args.usb_motor
    can_motor = next(m for m in MOTORS if m != usb_motor)

    if args.dry_run:
        vesc, teensy = FakeVesc(), NullTeensy()
        can_ids = {usb_motor: None, can_motor: args.can_id if args.can_id is not None else 1}
    else:
        vesc, fw, vport = find_vesc(ports, args.vesc_port)
        if not vesc:
            raise SystemExit("No VESC found on USB. Plugged in and powered? Try --vesc-port.")
        log.info("%s VESC: USB %s (%s, fw %d.%02d)", usb_motor, vesc.path, fw["hw"], fw["major"], fw["minor"])

        can_id = find_can_id(vesc, args.can_id)
        can_ids = {usb_motor: None}
        if can_id is not None:
            can_ids[can_motor] = can_id
            log.info("%s VESC: CAN id %d (via the %s VESC)", can_motor, can_id, usb_motor)
        elif args.usb_only:
            log.warning("no CAN VESC found; running the %s motor only", usb_motor)
        else:
            vesc.close()
            raise SystemExit(f"The {can_motor} VESC didn't answer on CAN. Check the CAN cable and that "
                             "both VESCs use the same CAN baud rate, or pass --can-id / --usb-only.")

        teensy_port = None if args.no_teensy else find_teensy(ports, vport, args.teensy_port)
        if not args.no_teensy and not teensy_port:
            vesc.close()
            raise SystemExit("No Teensy found. Pass --teensy-port, or --no-teensy to run without it.")
        log.info("teensy: %s", teensy_port or "disabled")

        if args.detect:
            time.sleep(1.0)
            log.info("radio: %s", "no channels from the receiver (transmitter off, not bound, or the wiring)"
                     if radio.channels is None or radio.stale() else
                     "hearing the transmitter, link quality %s%%" % (radio.link or {}).get("lq", "?"))
            vesc.close()
            return
        teensy = NullTeensy() if args.no_teensy else Teensy(teensy_port)
        if not args.no_checks:
            problem = teensy.selftest()
            if problem:
                teensy.close()
                vesc.close()
                raise SystemExit(f"Teensy self-test failed: {problem}")
            if not args.no_teensy:
                log.info("teensy: firmware v%d, watchdog OK", TEENSY_FW_VERSION)

    # ---- run ----
    loop = ControlLoop(inputs, vesc, teensy, can_ids, radio=radio,
                       checks=not args.no_checks, telemetry=args.telemetry, with_ramp=args.with_ramp)
    loop.start()

    stopping = threading.Event()

    def on_signal(signum, frame):
        stopping.set()
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    try:
        while not stopping.wait(1.0):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        log.info("shutting down")
        loop.shutdown()
        teensy.close()
        vesc.close()


if __name__ == "__main__":
    main()
