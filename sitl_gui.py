#!/usr/bin/env python3
"""ArduPilot SITL GUI: start copter/plane vehicles, watch every running SITL instance on a map,
command them, set the simulated wind (steady, random, or varying like real wind), and stream the
view from a vehicle's nose as RTSP video.

    python3 sitl_gui.py          (Windows: py sitl_gui.py, or pyw sitl_gui.py without a console window)

Standard library only: Python 3.8+ with tkinter (Debian, Ubuntu, Raspberry Pi OS: sudo apt install python3-tk).
Its look and layout pieces are in sitl_ui.py and its tile fetching in sitl_net.py, both beside this file.
Vehicles are started through sitl.ps1 / sitl.sh, so they get the same params, ports and run directories
as a command-line launch, and closing the window stops them.

The map shows every SITL instance on this machine however it was started: the GUI connects to each
instance's SERIAL2 TCP port (5763 + 10*N), which leaves TCP 5760 and UDP 14550 free for a GCS.
The map uses the same layers as Titan-Skynet: Esri World Imagery (satellite) and OpenStreetMap
(streets), cached in .cache/tiles. With Pillow installed (pip install pillow) satellite tiles load
faster: Tk can't decode Esri's JPEG tiles, so without it Esri renders each tile as a PNG instead.

The camera is sitl_video.py, loaded when it is first started. It alone needs more than the standard
library: pip install numpy moderngl av pillow (the launchers do that when run without arguments).
"""

import atexit
import base64
import collections
import errno
import math
import os
import queue
import random
import re
import selectors
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError:
    sys.exit('sitl_gui.py needs tkinter. On Debian, Ubuntu or Raspberry Pi OS: sudo apt install python3-tk')

import sitl_net
import sitl_ui as ui
from sitl_ui import INK, PANEL, WELL, FIELD, LINE, EDGE, TEXT, DIM, FAINT, GO, STOP, CAUTION, SELECT, SELECT_BG, ERR, WARN

# Folder with sitl.ps1 / sitl.sh, copter/, plane/ ...: next to the script, or next to the program when
# built with PyInstaller (the installers), whose own files are elsewhere; in a Mac app, Contents/Resources.
FROZEN = getattr(sys, 'frozen', False)
IS_WIN, IS_MAC = sys.platform == 'win32', sys.platform == 'darwin'
ROOT = os.path.dirname(os.path.abspath(sys.executable if FROZEN else __file__))
if FROZEN and IS_MAC:
    ROOT = os.path.join(os.path.dirname(ROOT), 'Resources')


def data_folder():
    """Where the runN folders and the map tiles go: beside the program, except for the installed Linux and macOS
    ones, which can't write there. sitl.sh is told by the same variable."""
    if os.environ.get('SITL_DATA'):
        return os.path.abspath(os.environ['SITL_DATA'])
    if not FROZEN or IS_WIN:
        return ROOT
    if IS_MAC:
        return os.path.expanduser('~/Library/Application Support/ArduPilot SITL')
    return os.path.join(os.environ.get('XDG_DATA_HOME') or os.path.expanduser('~/.local/share'), 'ardupilot-sitl')


DATA = data_folder()
APP_ID = 'ArduPilot.SITL'   # Windows taskbar identity; the installer's shortcuts use the same
MAX_INSTANCES = 100            # instances 0..99 are watched (sitl -Swarm launches up to 100)
SERIAL2_PORT = 5763            # SITL SERIAL2 TCP port of instance 0, +10 per instance
DEFAULT_HOME = 'Apollo XI'                # default home of sitl.ps1 / sitl.sh, from autotest/locations.txt
DEFAULT_CENTER = (34.174424, -118.480992)  # ... where the map opens
USER_AGENT = 'ardupilot-sitl-gui/1.0'
MODELS = {'copter': ('quad', 'hexa', 'octa'), 'plane': ('plane', 'quadplane')}
CAMERA_MODES = ('Analog 480p', 'Digital 720p', 'Digital 1080p')    # the keys of sitl_video.MODES
CAMERA_FPS = tuple(range(15, 61, 5))                               # sitl_video.RATES; 30 unless chosen otherwise
CAMERA_PORT = 8554             # RTSP port of the camera's stream
CAMERA_HOST = ''               # the address it listens on: all of this computer's, so other devices can watch too
CACHE_LIMIT = 300 << 20        # bytes of map tiles kept in .cache/tiles from one run to the next

# The theme's colours are sitl_ui's. These are the map's own: where no tile has come yet, and the vehicles'.
MAP_BG, TILE_EMPTY, TILE_LINE = '#131313', '#191919', '#252525'
PALETTE = ('#ff5c5c', '#4da3ff', '#3ddc84', '#ffb347', '#c084fc',
           '#ff7ac6', '#2dd4bf', '#facc15', '#a3e635', '#fb923c')

# --------------------------------------------------------------------------------------------- MAVLink
# Only the handful of messages this GUI reads and sends, so pymavlink isn't needed.


def x25crc(data, crc=0xFFFF):
    for b in data:
        t = (b ^ crc) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
    return crc


# msgid: (CRC_EXTRA, struct format of the leading fields we read, their names)
RX = {
    0: (50, '<IBBBBB', 'custom_mode type autopilot base_mode system_status mavlink_version'),
    1: (124, '<IIIHHhHHHHHHb', 'present enabled health load voltage_battery current_battery '
                               'drop_rate errors_comm errors1 errors2 errors3 errors4 battery_remaining'),
    22: (220, '<fHH16sB', 'param_value param_count param_index param_id param_type'),
    24: (24, '<QiiiHHHHBB', 'time_usec lat lon alt eph epv vel cog fix_type satellites_visible'),
    30: (39, '<Ifff', 'time_boot_ms roll pitch yaw'),
    33: (104, '<IiiiihhhH', 'time_boot_ms lat lon alt relative_alt vx vy vz hdg'),
    77: (143, '<HB', 'command result'),
    242: (104, '<iii', 'latitude longitude altitude'),
    253: (83, '<B50s', 'severity text'),
}
RX = {k: (crc, fmt, names.split(), struct.calcsize(fmt)) for k, (crc, fmt, names) in RX.items()}

MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511
CMD_NAMES = {22: 'Takeoff', 176: 'Set mode', 246: 'Restart', 400: 'Arm/disarm', 511: 'Set message interval'}
MAV_RESULTS = ('accepted', 'temporarily rejected', 'denied', 'unsupported', 'failed', 'in progress', 'cancelled')
STREAMS = {33: 5, 1: 1, 24: 1, 242: 0.5}   # telemetry asked of each vehicle: msgid -> Hz
# ... and of the one the camera is on, attitude (30) and position (33) for every picture. A vehicle refuses a rate
# above 0.8 of its loop rate (a plane's is 50 Hz) and keeps the last it accepted, so the rates are asked for in turn.
CAMERA_RATES = (20, 40)
GCS_SYSID, GCS_COMPID = 255, 190
# What a vehicle sends over UDP it sends on its SERIAL1, as long as that port speaks MAVLink (1, 2, or 43: high latency).
UDP_PORT_PARAM, MAVLINK_PROTOCOLS = 'SERIAL1_PROTOCOL', (1, 2, 43)

COPTER_MODES = {
    0: 'STABILIZE', 1: 'ACRO', 2: 'ALT_HOLD', 3: 'AUTO', 4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 7: 'CIRCLE',
    9: 'LAND', 11: 'DRIFT', 13: 'SPORT', 14: 'FLIP', 15: 'AUTOTUNE', 16: 'POSHOLD', 17: 'BRAKE', 18: 'THROW',
    19: 'AVOID_ADSB', 20: 'GUIDED_NOGPS', 21: 'SMART_RTL', 22: 'FLOWHOLD', 23: 'FOLLOW', 24: 'ZIGZAG',
    25: 'SYSTEMID', 26: 'AUTOROTATE', 27: 'AUTO_RTL', 28: 'TURTLE'}
PLANE_MODES = {
    0: 'MANUAL', 1: 'CIRCLE', 2: 'STABILIZE', 3: 'TRAINING', 4: 'ACRO', 5: 'FBWA', 6: 'FBWB', 7: 'CRUISE',
    8: 'AUTOTUNE', 10: 'AUTO', 11: 'RTL', 12: 'LOITER', 13: 'TAKEOFF', 14: 'AVOID_ADSB', 15: 'GUIDED',
    17: 'QSTABILIZE', 18: 'QHOVER', 19: 'QLOITER', 20: 'QLAND', 21: 'QRTL', 22: 'QAUTOTUNE', 23: 'QACRO',
    24: 'THERMAL', 25: 'LOITER_ALT_QLAND', 26: 'AUTOLAND'}
# Modes offered in the GUI (the tables above still name whatever a vehicle reports). Stick-flown modes
# such as LOITER, ALT_HOLD or FBWA are left out: SITL's throttle stick rests at minimum, so a copter
# put in one sinks to the ground and a plane glides down.
COPTER_MENU = ('GUIDED', 'AUTO', 'BRAKE', 'RTL', 'SMART_RTL', 'LAND')
PLANE_MENU = ('TAKEOFF', 'GUIDED', 'AUTO', 'LOITER', 'CIRCLE', 'RTL', 'QLAND', 'QRTL')
MAV_TYPES = {1: 'Plane', 2: 'Quad', 3: 'Coax', 4: 'Heli', 13: 'Hexa', 14: 'Octa', 15: 'Tri', 29: 'Dodeca'}
MAV_TYPES.update({t: 'VTOL' for t in range(19, 26)})
PLANE_TYPES = {1} | set(range(19, 26))
GPS_FIX = ('no GPS', 'no fix', '2D', '3D', 'DGPS', 'RTK float', 'RTK')


class MavParser:
    """Splits a MAVLink 1/2 byte stream into frames; returns (sysid, compid, msgid, fields) for messages in RX."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        buf = self.buf
        buf += data
        out = []
        while True:
            starts = [i for i in (buf.find(0xFD), buf.find(0xFE)) if i >= 0]
            if not starts:
                buf.clear()
                break
            if min(starts):
                del buf[:min(starts)]
            if buf[0] == 0xFD:
                if len(buf) < 10:
                    break
                end = 10 + buf[1]
                total = end + 2 + (13 if buf[2] & 1 else 0)   # + signature
                sysid, compid, msgid = buf[5], buf[6], buf[7] | buf[8] << 8 | buf[9] << 16
            else:
                if len(buf) < 6:
                    break
                end = 6 + buf[1]
                total = end + 2
                sysid, compid, msgid = buf[3], buf[4], buf[5]
            if len(buf) < total:
                break
            spec = RX.get(msgid)
            if spec is None:          # not ours: skip the whole frame unchecked
                del buf[:total]
                continue
            crc_extra, fmt, names, size = spec
            if x25crc((crc_extra,), x25crc(buf[1:end])) != buf[end] | buf[end + 1] << 8:
                del buf[:1]           # bad CRC: resync on the next start byte
                continue
            # MAVLink 2 trims trailing zero bytes from payloads; put them back.
            payload = bytes(buf[end - buf[1]:end])[:size].ljust(size, b'\0')
            out.append((sysid, compid, msgid, dict(zip(names, struct.unpack(fmt, payload)))))
            del buf[:total]
        return out


def mav_pack(seq, msgid, crc_extra, payload):
    """One MAVLink 2 frame from this GCS."""
    payload = payload.rstrip(b'\0') or b'\0'
    hdr = struct.pack('<BBBBBBHB', len(payload), 0, 0, seq, GCS_SYSID, GCS_COMPID, msgid & 0xFFFF, msgid >> 16)
    crc = x25crc((crc_extra,), x25crc(hdr + payload))
    return b'\xfd' + hdr + payload + struct.pack('<H', crc)


def wait_for(cond, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.1)
    return cond()

# --------------------------------------------------------------------------------------------- vehicles


class Vehicle:
    """Latest telemetry of one SITL instance: written by its Link thread, read by the UI under Fleet.lock."""

    def __init__(self, inst):
        self.inst = inst
        self.sysid = None
        self.mav_type = 0
        self.custom_mode = None
        self.armed = False
        self.lat = self.lon = None
        self.alt = self.hdg = self.gs = 0.0
        self.volt = self.batt = None
        self.fix = self.sats = 0
        self.home = None
        self.trail = collections.deque(maxlen=1500)
        self.udp_boot = self.udp_now = None    # UDP_PORT_PARAM as it started with, which is what counts, and as it is set
        self.udp_asked = 0.0                   # when it was last asked for
        self.udp_quiet = False                 # nothing to say about it: being put right, or dismissed

    @property
    def is_plane(self):
        return self.mav_type in PLANE_TYPES

    @property
    def modes(self):
        return PLANE_MODES if self.is_plane else COPTER_MODES

    def mode_name(self):
        if self.custom_mode is None:
            return ''
        return self.modes.get(self.custom_mode, 'mode %d' % self.custom_mode)


class Link(threading.Thread):
    """TCP connection to one SITL instance's SERIAL2: reads telemetry into a Vehicle and sends commands."""

    def __init__(self, sock, inst, fleet):
        super().__init__(daemon=True)
        self.sock, self.inst, self.fleet = sock, inst, fleet
        self.vehicle = Vehicle(inst)
        self.parser = MavParser()
        self.seq = 0
        self.send_lock = threading.Lock()
        self.last_pos = self.last_request = 0.0
        self.track = None      # sitl_video.Track while the camera is on this vehicle

    def run(self):
        self.sock.settimeout(1.0)
        try:
            while not self.fleet.stopping:
                try:
                    data = self.sock.recv(65536)
                except socket.timeout:
                    data = None
                if data == b'':
                    break
                if data:
                    msgs = self.parser.feed(data)
                    with self.fleet.lock:
                        for m in msgs:
                            self.handle(*m)
                # Ask for telemetry once the vehicle is known, and again if it stops coming (e.g. after a reboot).
                now = time.time()
                if self.vehicle.sysid is not None and now - self.last_pos > 3 and now - self.last_request > 5:
                    self.request_streams()
        except OSError:
            pass
        finally:
            self.sock.close()
            self.fleet.link_closed(self)

    def handle(self, sysid, compid, msgid, f):
        v = self.vehicle
        if msgid == 0:
            # The autopilot itself, not a GCS or gimbal heartbeat routed through it.
            if compid != 1 or f['autopilot'] == 8:
                return
            if v.sysid is None:
                self.fleet.events.put(('hello', self.inst, sysid))
            v.sysid, v.mav_type, v.custom_mode = sysid, f['type'], f['custom_mode']
            v.armed = bool(f['base_mode'] & 128)
        elif sysid != v.sysid:
            return
        elif msgid == 33:
            self.last_pos = time.time()   # the stream is flowing, even if this position isn't usable yet
            # Until GPS has a fix, a plane reports a dead-reckoned position that starts at 0,0.
            if v.fix < 3 or (f['lat'] == 0 and f['lon'] == 0):
                return
            v.lat, v.lon = f['lat'] / 1e7, f['lon'] / 1e7
            v.alt = f['relative_alt'] / 1000.0
            if self.track is not None:
                self.track.position(f['time_boot_ms'], v.lat, v.lon, f['alt'] / 1000.0, v.alt)
            v.gs = math.hypot(f['vx'], f['vy']) / 100.0
            if f['hdg'] != 65535:
                v.hdg = f['hdg'] / 100.0
            if not v.trail:
                v.trail.append((v.lat, v.lon))
            else:
                moved = abs(v.trail[-1][0] - v.lat) + abs(v.trail[-1][1] - v.lon)
                if moved > 0.02:        # a jump of kilometres: start a new trail
                    v.trail.clear()
                if moved > 5e-6:        # ~0.5 m
                    v.trail.append((v.lat, v.lon))
        elif msgid == 30:
            if self.track is not None:
                self.track.attitude(f['time_boot_ms'], f['roll'], f['pitch'], f['yaw'])
        elif msgid == 1:
            v.volt = None if f['voltage_battery'] == 65535 else f['voltage_battery'] / 1000.0
            v.batt = None if f['battery_remaining'] < 0 else f['battery_remaining']
        elif msgid == 24:
            v.fix, v.sats = f['fix_type'], f['satellites_visible']
        elif msgid == 242:
            v.home = (f['latitude'] / 1e7, f['longitude'] / 1e7)
        elif msgid == 22:
            name = f['param_id'].split(b'\0', 1)[0].decode('ascii', 'replace')
            if name.startswith('SIM_WIND'):
                self.fleet.events.put(('param', self.inst, name, f['param_value']))
            elif name == UDP_PORT_PARAM:
                v.udp_now = int(f['param_value'])
                if v.udp_boot is None:
                    v.udp_boot = v.udp_now
        elif msgid == 253:
            text = f['text'].split(b'\0', 1)[0].decode('ascii', 'replace')
            self.fleet.events.put(('text', self.inst, f['severity'], text))
        elif msgid == 77:
            self.fleet.events.put(('ack', self.inst, f['command'], f['result']))

    def send(self, msgid, crc_extra, payload):
        with self.send_lock:
            frame = mav_pack(self.seq, msgid, crc_extra, payload)
            self.seq = (self.seq + 1) & 0xFF
            try:
                self.sock.sendall(frame)
            except OSError:
                pass

    def command(self, cmd, *params):
        p = (list(params) + [0.0] * 7)[:7]
        self.send(76, 152, struct.pack('<7fHBBB', *p, cmd, self.vehicle.sysid or 0, 1, 0))   # COMMAND_LONG

    def set_param(self, name, value):
        self.send(23, 168, struct.pack('<fBB16sB', value, self.vehicle.sysid or 0, 1, name.encode(), 9))  # PARAM_SET

    def request_param(self, name):
        self.send(20, 214, struct.pack('<hBB16s', -1, self.vehicle.sysid or 0, 1, name.encode()))  # PARAM_REQUEST_READ

    def set_wind(self, direction, speed, turbulence=None):
        self.set_param('SIM_WIND_DIR', direction)
        self.set_param('SIM_WIND_SPD', speed)
        if turbulence is not None:
            self.set_param('SIM_WIND_TURB', turbulence)

    def request_streams(self):
        self.last_request = time.time()
        for msgid, hz in STREAMS.items():
            if msgid != 33 or self.track is None:
                self.command(MAV_CMD_SET_MESSAGE_INTERVAL, msgid, 1e6 / hz)
        if self.track is not None:
            for hz in CAMERA_RATES:
                for msgid in (30, 33):
                    self.command(MAV_CMD_SET_MESSAGE_INTERVAL, msgid, 1e6 / hz)

    def watch(self, track):
        """Puts the camera on this vehicle (track: a sitl_video.Track), or takes it off (None)."""
        was, self.track = self.track, track
        if track is None and was is not None:
            self.command(MAV_CMD_SET_MESSAGE_INTERVAL, 30, 0)     # attitude back to its own rate
        self.request_streams()

    def set_mode(self, name):
        num = next((k for k, n in self.vehicle.modes.items() if n == name), None)
        if num is not None:
            self.command(MAV_CMD_DO_SET_MODE, 1, num)   # 1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        return num is not None

    def takeoff(self, alt):
        """Copter: GUIDED, arm, takeoff. Plane: TAKEOFF mode (climbs to TKOFF_ALT), arm. Runs on its own thread."""
        v = self.vehicle

        def note(text, tag=''):
            self.fleet.events.put(('note', self.inst, text, tag))
        if v.armed and v.alt > 1:
            return note('takeoff: already flying', 'warn')
        mode = 'TAKEOFF' if v.is_plane else 'GUIDED'
        if v.is_plane:
            self.set_param('TKOFF_ALT', alt)
        self.set_mode(mode)
        if not wait_for(lambda: v.mode_name() == mode, 3):
            return note('takeoff: did not switch to %s' % mode, 'warn')
        if not v.armed:
            self.command(MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if not wait_for(lambda: v.armed, 5):
                return note('takeoff: not armed (see the PreArm messages)', 'warn')
        if not v.is_plane:
            self.command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        note('taking off to %g m' % alt)

    def fix_udp(self):
        """Sets the port it sends UDP on back to MAVLink and restarts it, which is when that takes effect. Armed, it
        would refuse to restart, and is left flying. Runs on its own thread."""
        v = self.vehicle

        def note(text, tag=''):
            self.fleet.events.put(('note', self.inst, text, tag))
        v.udp_quiet = True
        self.set_param(UDP_PORT_PARAM, 2)
        if not wait_for(lambda: v.udp_now in MAVLINK_PROTOCOLS, 3):
            note('did not take %s' % UDP_PORT_PARAM, 'err')
        elif v.armed:
            note('set to send to ground stations, but only from its next start, as it is armed: disarm it and press '
                 'Fix and restart again', 'warn')
        else:
            time.sleep(1)                  # for the setting to reach its eeprom file
            self.command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
            time.sleep(8)                  # by then this link is history, and the vehicle has a new one
        v.udp_quiet = False


def ou_step(x, dt, tau, sd):
    """One step of an Ornstein-Uhlenbeck process: a random walk pulled back to 0 (time constant tau, spread sd)."""
    return x - x * dt / tau + sd * math.sqrt(2 * dt / tau) * random.gauss(0, 1)


class Wind:
    """The wind the GUI gives every vehicle (SIM_WIND_DIR/SPD/TURB): steady, or varying like real wind.

    Varying wind wanders in direction (more in light air) and drifts in speed over tens of seconds,
    with a gust every ~25 s on average; SIM_WIND_TURB adds SITL's own fast turbulence on top.
    Direction is where the wind blows from, in degrees, as in weather reports.
    """

    def __init__(self):
        self.active = False    # set by the user in this session (until then the GUI leaves wind alone)
        self.known = False     # something to show: set here, or read from a vehicle
        self.direction = self.speed = self.turbulence = 0.0
        self.vary = False
        self.now_dir = self.now_speed = 0.0
        self._dir_off = self._spd_off = 0.0
        self._gust_start = None
        self._next_gust = 0.0

    def set(self, direction, speed, turbulence, vary):
        self.active = self.known = True
        self.direction, self.speed, self.turbulence, self.vary = direction % 360, speed, turbulence, vary
        self.now_dir, self.now_speed = self.direction, speed
        self._dir_off = self._spd_off = 0.0
        self._gust_start = None
        self._next_gust = time.time() + random.uniform(5, 20)

    def step(self, dt):
        if not (self.vary and self.speed > 0):
            self.now_dir, self.now_speed = self.direction, self.speed
            return
        now = time.time()
        self._dir_off = ou_step(self._dir_off, dt, 90.0, max(8.0, 30.0 - 2.0 * self.speed))
        self._spd_off = max(-0.6, min(0.6, ou_step(self._spd_off, dt, 40.0, 0.2)))
        gust = 0.0
        if self._gust_start is None and now >= self._next_gust:
            self._gust_start = now
            self._gust_amp = self.speed * random.uniform(0.25, 0.55)
            self._gust_hold = random.uniform(2.0, 6.0)
        if self._gust_start is not None:   # up over 2 s, hold, die away over 4 s
            t = now - self._gust_start
            if t < 2.0:
                gust = self._gust_amp * t / 2.0
            elif t < 2.0 + self._gust_hold:
                gust = self._gust_amp
            elif t < 6.0 + self._gust_hold:
                gust = self._gust_amp * (1 - (t - 2.0 - self._gust_hold) / 4.0)
            else:
                self._gust_start = None
                self._next_gust = now + random.expovariate(1 / 25.0)
        self.now_dir = (self.direction + self._dir_off) % 360
        self.now_speed = max(0.0, self.speed * (1 + self._spd_off) + gust)


class Fleet:
    """Finds SITL instances on this machine and keeps one Link per instance."""

    def __init__(self, events):
        self.events = events
        self.lock = threading.Lock()
        self.links = {}
        self.stopping = False
        threading.Thread(target=self._scan, daemon=True).start()

    def _scan(self):
        # Non-blocking connects to every free SERIAL2 port at once: on Windows a refused
        # loopback connect takes ~2 s, so probing one port at a time would be far too slow.
        while not self.stopping:
            with self.lock:
                busy = set(self.links)
            sel = selectors.DefaultSelector()
            for inst in range(MAX_INSTANCES):
                if inst in busy:
                    continue
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.setblocking(False)
                if s.connect_ex(('127.0.0.1', SERIAL2_PORT + 10 * inst)) in (0, errno.EINPROGRESS, errno.EWOULDBLOCK):
                    sel.register(s, selectors.EVENT_WRITE, inst)
                else:
                    s.close()
            deadline = time.time() + 1.0
            while sel.get_map() and time.time() < deadline:
                for key, _ in sel.select(deadline - time.time()):
                    s = key.fileobj
                    sel.unregister(s)
                    if s.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR) == 0:
                        self._add(s, key.data)
                    else:
                        s.close()
            for key in list(sel.get_map().values()):
                sel.unregister(key.fileobj)
                key.fileobj.close()
            sel.close()
            time.sleep(1.0)

    def _add(self, sock, inst):
        sock.setblocking(True)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        link = Link(sock, inst, self)
        with self.lock:
            self.links[inst] = link
        link.start()

    def link_closed(self, link):
        with self.lock:
            if self.links.get(link.inst) is link:
                del self.links[link.inst]
        if link.vehicle.sysid is not None:
            self.events.put(('gone', link.inst))

    def drop_all(self):
        """Hangs up every link now (after their vehicles were stopped) rather than when each notices."""
        with self.lock:
            links = list(self.links.values())
        for link in links:
            try:
                link.sock.shutdown(socket.SHUT_RDWR)   # wakes the link's blocked recv, which then closes it
            except OSError:
                pass

# --------------------------------------------------------------------------------------------- launching


class Launch:
    """One sitl.ps1 / sitl.sh run started from the GUI."""

    def __init__(self, proc, label, insts, tcp=None, udp=True):
        self.proc, self.label, self.insts = proc, label, insts
        self.tcp = tcp or {}   # {instance: its TCP port for a GCS}
        self.udp = udp         # they are to send MAVLink over UDP
        self.stopped = False   # stopped on purpose: its exit isn't an error
        self.killed = set()    # its vehicles stopped one by one

    @property
    def running(self):
        return self.proc.poll() is None


def launch_command(vehicle, model, home, swarm, spacing, speedup, inst, wipe, log, tcp_port='', udp_out=''):
    """tcp_port / udp_out: '' for the launcher's defaults (5760+10N; 127.0.0.1:14550...), udp_out 'off' for none."""
    opts = [('Model', model), ('Home', home), ('Swarm', swarm), ('Spacing', '%g' % spacing),
            ('Speedup', '%g' % speedup), ('Instance', inst), ('TcpPort', tcp_port), ('UdpOut', udp_out)]
    if IS_WIN:
        cmd = ['powershell.exe', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File',
               os.path.join(ROOT, 'sitl.ps1'), vehicle]
        # -Name:value, so a home such as "-35.36,149.16,584,353" isn't taken for a parameter name.
        cmd += ['-%s:%s' % (k, v) for k, v in opts if v != '']
        cmd += ['-Wipe'] * wipe + ['-Log'] * log
    else:
        cmd = ['bash', os.path.join(ROOT, 'sitl.sh'), vehicle]
        for k, v in opts:
            if v != '':
                cmd += ['--' + k.lower(), str(v)]
        cmd += ['--wipe'] * wipe + ['--log'] * log
    return cmd


def launch_env():
    """The environment sitl.sh runs in: told where to write, and without the library path the packaged program
    set for itself, whose libraries are not for the programs it starts."""
    env = dict(os.environ, SITL_DATA=DATA)
    if FROZEN:
        for name in ('LD_LIBRARY_PATH', 'DYLD_LIBRARY_PATH'):
            env.pop(name, None)
            if env.get(name + '_ORIG'):
                env[name] = env[name + '_ORIG']
    return env


POPEN_KW = ({'creationflags': subprocess.CREATE_NO_WINDOW} if IS_WIN else
            {'start_new_session': True, 'env': launch_env()})


def kill_tree(proc):
    """Stops a launch and the SITL processes it started."""
    if proc.poll() is not None:
        return
    if IS_WIN:
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(proc.pid)], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, creationflags=subprocess.CREATE_NO_WINDOW)
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)   # sitl.sh runs in its own process group
        proc.wait(3)
    except ProcessLookupError:
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def unix_processes():
    """[(pid, command line)] of every process, on Linux and macOS."""
    found = []
    if IS_MAC:
        out = subprocess.run(['ps', '-axww', '-o', 'pid=,command='], capture_output=True, timeout=10).stdout
        for line in out.decode('utf-8', 'replace').splitlines():
            pid, _, cmd = line.strip().partition(' ')
            if pid.isdigit():
                found.append((int(pid), cmd.strip()))
        return found
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open('/proc/%s/cmdline' % pid, 'rb') as f:
                found.append((int(pid), f.read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()))
        except OSError:
            pass
    return found


def working_folder(pid):
    """The folder a process runs in ('' if it can't be told), on Linux and macOS."""
    try:
        if IS_MAC:
            out = subprocess.run(['lsof', '-a', '-p', str(pid), '-d', 'cwd', '-Fn'], capture_output=True, timeout=10).stdout
            return next((x[1:] for x in out.decode('utf-8', 'replace').splitlines() if x.startswith('n')), '')
        return os.readlink('/proc/%d/cwd' % pid)
    except (OSError, subprocess.SubprocessError):
        return ''


INSTANCE_ARG = re.compile(r'(?:^|\s)(?:-I|--instance)[\s=]+(\d+)(?=\s|$)')


def port_owners():
    """{port: PIDs} of the TCP ports programs listen or are connected on, on Windows."""
    owners = {}
    out = subprocess.run(['netstat', '-ano', '-p', 'tcp'], capture_output=True, text=True, errors='replace', timeout=30,
                         creationflags=subprocess.CREATE_NO_WINDOW).stdout
    for line in out.splitlines():
        parts = line.split()               # protocol, own address, the other's, state (in Windows' language), PID
        if len(parts) >= 5 and parts[0] == 'TCP' and parts[-1].isdigit():
            port = parts[1].rpartition(':')[2]
            owners.setdefault(int(port), set()).add(int(parts[-1]))
    return owners


def sitl_pids(insts):
    """{instance: PIDs} of the SITL processes of these instances that sitl.ps1 / sitl.sh started from this folder.

    Other simulators on the machine (another copy of SITL, a GCS's own) never match: on Windows
    the binary must be this folder's, elsewhere the process must run in our runN folder.
    """
    pids = {inst: [] for inst in insts}
    if IS_WIN:
        # A vehicle that restarts (as a GCS may ask of it) goes on as a new process there, with no arguments to tell
        # its instance by and, from the second time on, no living parent. It is known by the port this GUI talks to.
        owners = port_owners()
        query = ("Get-CimInstance Win32_Process -Filter \"Name='ArduCopter.exe' or Name='ArduPlane.exe'\" | "
                 "ForEach-Object { '{0}|{1}|{2}' -f $_.ProcessId, $_.ExecutablePath, $_.CommandLine }")
        out = subprocess.run(['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', query],
                             capture_output=True, text=True, timeout=30,
                             creationflags=subprocess.CREATE_NO_WINDOW).stdout
        here = os.path.normcase(os.path.join(ROOT, ''))
        for line in out.splitlines():
            pid, exe, cmd = (line.split('|', 2) + ['', ''])[:3]
            if not pid.isdigit() or not os.path.normcase(exe).startswith(here):
                continue
            m = INSTANCE_ARG.search(cmd)
            for inst in pids:
                if int(m.group(1)) == inst if m else int(pid) in owners.get(SERIAL2_PORT + 10 * inst, ()):
                    pids[inst].append(int(pid))
    else:
        for pid, cmd in unix_processes():
            m = INSTANCE_ARG.search(cmd)
            inst = int(m.group(1)) if m else None
            if (inst in pids and SITL_PATH.match(cmd) and os.path.realpath(working_folder(pid)) in
                    {os.path.realpath(os.path.join(DATA, v, 'run%d' % inst)) for v in ('copter', 'plane')}):
                pids[inst].append(pid)
    return pids


def stop_sitl(insts):
    """Ends these SITL vehicles (not their launch: a swarm's others keep running). Returns {instance: PIDs ended}."""
    found = sitl_pids(insts)
    for pid in (pid for pids in found.values() for pid in pids):
        try:
            os.kill(pid, signal.SIGTERM)    # on Windows: TerminateProcess
        except OSError:
            pass
    return found


# ArduPilot SITL binaries (on Windows with .exe and capitals, e.g. ArduCopter.exe).
SITL_NAMES = ('arducopter', 'arducopter-heli', 'arduplane', 'ardurover', 'ardusub', 'antennatracker', 'blimp')
SITL_PATH = re.compile(r'(?:.*?/)?(?:%s)(?=\s|$)' % '|'.join(SITL_NAMES), re.I)       # at the start of a command line
SITL_MODEL_ARG = re.compile(r'(?:^|\s)(?:-M|--model)(?:[\s=]|$)')


def all_sitl_processes():
    """[(pid, path)] of every ArduPilot SITL process on this computer, whoever started it.

    Elsewhere than on Windows a process must also carry SITL's -M/--model argument: a Linux flight controller (a
    Navio, say) runs the same binary names for real, and is never touched. On Windows these binaries are SITL.
    """
    found = []
    if IS_WIN:
        names = ' or '.join("Name='%s.exe'" % n for n in SITL_NAMES)
        query = ("Get-CimInstance Win32_Process -Filter \"%s\" | "
                 "ForEach-Object { '{0}|{1}' -f $_.ProcessId, $_.ExecutablePath }" % names)
        out = subprocess.run(['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', query],
                             capture_output=True, text=True, timeout=30,
                             creationflags=subprocess.CREATE_NO_WINDOW).stdout
        for line in out.splitlines():
            pid, _, path = line.partition('|')
            if pid.strip().isdigit():
                found.append((int(pid), path.strip()))
    else:
        for pid, cmd in unix_processes():
            m = SITL_PATH.match(cmd)          # the program itself, not one given its path ("gdb .../arduplane"):
            if m and SITL_MODEL_ARG.search(cmd) and ('/' not in m.group() or os.path.exists(m.group())):
                found.append((pid, m.group()))
    return found


def pid_alive(pid):
    if IS_WIN:
        import ctypes
        k = ctypes.WinDLL('kernel32', use_last_error=True)
        h = k.OpenProcess(0x1000, False, pid)            # PROCESS_QUERY_LIMITED_INFORMATION
        if not h:
            return ctypes.get_last_error() == 5           # access denied: it exists, it's just not ours
        try:
            code = ctypes.c_ulong()
            return bool(k.GetExitCodeProcess(h, ctypes.byref(code))) and code.value == 259   # STILL_ACTIVE
        finally:
            k.CloseHandle(h)
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def terminate(procs, timeout=5.0):
    """Ends (pid, path) processes and waits until they are gone. Returns the ones still running."""
    for pid, _ in procs:
        try:
            os.kill(pid, signal.SIGTERM)    # on Windows: TerminateProcess
        except OSError:
            pass
    end = time.time() + timeout
    left = [p for p in procs if pid_alive(p[0])]
    while left and time.time() < end:
        time.sleep(0.2)
        left = [p for p in left if pid_alive(p[0])]
    if left and not IS_WIN:
        for pid, _ in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        time.sleep(0.5)
        left = [p for p in left if pid_alive(p[0])]
    return left


def port_free(proto, port):
    """Whether SITL could listen on this port now (nothing else holds it)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM if proto == 'TCP' else socket.SOCK_DGRAM)
    try:
        if not IS_WIN:   # as SITL does: a closed connection lingering in TIME_WAIT doesn't count
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('', port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def taken_ports(insts, tcp_first=None):
    """Ports the SITL instances insts would listen on that something already holds: [(proto, port, inst, use)]."""
    taken = []
    for k, inst in enumerate(insts):
        for proto, port, use in (('TCP', tcp_first + 10 * k if tcp_first else 5760 + 10 * inst, 'GCS'),
                                 ('TCP', SERIAL2_PORT + 10 * inst, 'this GUI'),
                                 ('UDP', 5501 + 10 * inst, 'RC input')):
            if not port_free(proto, port):
                taken.append((proto, port, inst, use))
    return taken


def lan_address():
    """This computer's address on the local network, or None."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('192.0.2.1', 9))    # sends nothing: only asks which of our addresses a packet would leave from
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def read_locations():
    names = []
    try:
        with open(os.path.join(ROOT, 'autotest', 'locations.txt'), encoding='utf-8', errors='replace') as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith('#') and '=' in line:
                    names.append(line.split('=', 1)[0].strip())
    except OSError:
        pass
    return sorted(names, key=str.lower)


def location_of(home):
    """(lat, lon, heading) of a Home as the launch bar takes it: a name from locations.txt, or lat,lon,alt,heading."""
    def numbers(text):
        try:
            v = [float(x) for x in text.split(',')]
            return (v[0], v[1], v[3] if len(v) > 3 else 0.0) if len(v) >= 2 else None
        except ValueError:
            return None
    try:
        with open(os.path.join(ROOT, 'autotest', 'locations.txt'), encoding='utf-8', errors='replace') as f:
            for line in f:
                name, eq, value = line.partition('=')
                if eq and name.strip().lower() == home.strip().lower():
                    return numbers(value)
    except OSError:
        pass
    return numbers(home)

# --------------------------------------------------------------------------------------------- map


def to_world(lat, lon, z, tile=256):
    """Web Mercator pixel coordinates at zoom z."""
    n = tile << z
    s = math.sin(math.radians(max(-85.05, min(85.05, lat))))
    return (lon + 180.0) / 360.0 * n, (0.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)) * n


def from_world(x, y, z, tile=256):
    n = tile << z
    return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n)))), x / n * 360.0 - 180.0


try:   # optional: decodes Esri's JPEG imagery tiles, which Tk can't
    from io import BytesIO
    from PIL import Image
except ImportError:
    Image = None

# Same layers as Titan-Skynet's map: Esri World Imagery and OpenStreetMap.
MAP_STYLES = {
    'Satellite': 'Imagery \u00a9 Esri, Maxar, Earthstar Geographics',
    'Streets': '\u00a9 OpenStreetMap contributors',
}
ESRI = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/'
WEB_MERCATOR_HALF = 20037508.342789244


def tile_source(style, z, x, y, px):
    """(URL, cache file name) of a px-sized tile."""
    if style == 'Streets':
        return 'https://tile.openstreetmap.org/%d/%d/%d.png' % (z, x, y), 'streets/%d/%d/%d.png' % (z, x, y)
    if Image is not None:   # the cached JPEG tiles, as Skynet loads them
        return ESRI + 'tile/%d/%d/%d' % (z, y, x), 'satellite/%d/%d/%d.jpg' % (z, x, y)
    # Without Pillow, have Esri render the same imagery as PNG (slower, bigger, but needs nothing installed).
    size = 2 * WEB_MERCATOR_HALF / (1 << z)
    x0, y1 = -WEB_MERCATOR_HALF + x * size, WEB_MERCATOR_HALF - y * size
    return (ESRI + 'export?bbox=%.4f,%.4f,%.4f,%.4f&bboxSR=3857&imageSR=3857&size=%d,%d&format=png&f=image'
            % (x0, y1 - size, x0 + size, y1, px, px), 'satellite-png%d/%d/%d/%d.png' % (px, z, x, y))


def to_png(data, px):
    """Tile bytes as a px-sized PNG for Tk, via Pillow when it's there (else Tk gets the bytes as they are)."""
    if Image is None or not data:
        return data
    try:
        im = Image.open(BytesIO(data))
        if im.format == 'PNG' and im.width >= px:
            return data
        im = im.convert('RGB')
        if im.width < px:
            im = im.resize((px, px), Image.BICUBIC)
        out = BytesIO()
        im.save(out, 'PNG', compress_level=1)
        return out.getvalue()
    except Exception:
        return b''


class TileCache:
    """Map tiles: an in-memory LRU over a disk cache in .cache/tiles, fetched by worker threads."""
    MAX_AGE = 30 * 86400

    def __init__(self, tile_px):
        self.px = tile_px              # 256, or 512 on high-DPI screens
        self.style = 'Satellite'
        self.dir = os.path.join(DATA, '.cache', 'tiles')
        self.mem = collections.OrderedDict()
        self.pending = set()
        self.failed = {}
        self.visible = set()
        self.todo = queue.Queue()
        self.done = queue.Queue()
        self.online = None
        # 2 connections, as tile servers ask; 4 when Esri renders PNGs, which take ~1 s each.
        for _ in range(2 if Image is not None else 4):
            threading.Thread(target=self._worker, daemon=True).start()

    def begin(self):
        self.visible = set()

    def get(self, z, x, y):
        key = (self.style, z, x, y)
        self.visible.add(key)
        img = self.mem.get(key)
        if img is not None:
            self.mem.move_to_end(key)
            return img
        if key not in self.pending and time.time() - self.failed.get(key, 0) > 30:
            self.pending.add(key)
            self.todo.put(key)
        return None

    def poll(self):
        """Turns fetched tiles into images (Tk objects belong to the UI thread). True if any arrived."""
        got = False
        while True:
            try:
                key, data = self.done.get_nowait()
            except queue.Empty:
                break
            self.pending.discard(key)
            if data is None:            # scrolled out of view before its turn
                continue
            try:
                if not data:
                    raise tk.TclError('no tile')
                img = tk.PhotoImage(data=base64.b64encode(data).decode('ascii'), format='png')
                if 0 < img.width() < self.px:          # 256 px tiles on a high-DPI screen
                    img = img.zoom(self.px // img.width())
                self.mem[key] = img
                got = True
            except tk.TclError:
                self.failed[key] = time.time()
        while len(self.mem) > 600:
            self.mem.popitem(last=False)
        return got

    def _worker(self):
        fetcher = sitl_net.Fetcher(USER_AGENT)       # this worker's connections, kept open from tile to tile
        while True:
            key = self.todo.get()
            if key not in self.visible:
                self.done.put((key, None))
                continue
            url, name = tile_source(*key, self.px)
            path = os.path.join(self.dir, *name.split('/'))
            cached, fresh = b'', False
            try:
                with open(path, 'rb') as f:
                    cached = f.read()
                fresh = time.time() - os.path.getmtime(path) < self.MAX_AGE
            except OSError:
                pass
            data = cached if fresh else self._download(fetcher, url, path) or cached
            self.done.put((key, to_png(data, self.px)))

    def _download(self, fetcher, url, path):
        try:
            status, data = fetcher.get(url)
        except OSError:
            self.online = False
            return b''
        self.online = True
        if status != 200:
            return b''
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + '.tmp', 'wb') as f:
                f.write(data)
            os.replace(path + '.tmp', path)
        except OSError:
            pass
        return data


def trim_tile_cache(limit=CACHE_LIMIT):
    """Keeps .cache/tiles within its limit by deleting the tiles downloaded longest ago. Done when the window
    closes: the camera fetches fine tiles all along a flight, so the cache would otherwise grow without end."""
    files, folders = [], [os.path.join(DATA, '.cache', 'tiles')]
    while folders:
        try:
            with os.scandir(folders.pop()) as entries:
                for e in entries:
                    if e.is_dir(follow_symlinks=False):
                        folders.append(e.path)
                    else:
                        st = e.stat(follow_symlinks=False)
                        files.append((st.st_mtime, st.st_size, e.path))
        except OSError:
            pass
    total = sum(f[1] for f in files)
    for _, size, path in sorted(files):
        if total <= limit:
            break
        try:
            os.remove(path)
            total -= size
        except OSError:
            pass
    return total


def fmt(value, digits=1):
    """Number without a '-0.0' for tiny negatives."""
    return '%.*f' % (digits, 0.0 if abs(value) < 0.5 * 10 ** -digits else value)


# On a Mac the right button is the second one, and Control with the left one stands in for it.
RIGHT_CLICK = ('<Button-2>', '<Control-Button-1>') if IS_MAC else ('<Button-3>',)
ADD_KEY = 0x8 if IS_MAC else 0x4         # held in a click to add to the selection: Command, or Ctrl


class MapView:
    """The map, and on it everything that belongs to the map: its own controls (zoom, fit, follow, the kind of
    map), the scale, the wind and the camera's picture, all drawn on the canvas so the map keeps the whole pane."""
    MIN_ZOOM, MAX_ZOOM = 2, 19
    OPEN_ZOOM = 16          # how close the map opens, and shows a place it is sent to

    def __init__(self, parent, app):
        self.app, self.th = app, app.theme
        self.s = s = app.scale
        self.T = 512 if s >= 1.5 else 256      # on-screen tile size: retina tiles on high-DPI screens
        self.frame = tk.Frame(parent, background=MAP_BG)
        self.follow = tk.BooleanVar()
        self.v_style = tk.StringVar(value='Satellite')
        self.canvas = c = tk.Canvas(self.frame, bg=MAP_BG, highlightthickness=0, borderwidth=0)
        c.pack(fill='both', expand=True)
        self.font, self.small = self.th.strong, self.th.small
        self.tiles = TileCache(self.T)
        self.zoom = self.OPEN_ZOOM
        self.cx, self.cy = to_world(*DEFAULT_CENTER, self.zoom, self.T)
        self.snaps, self.selected, self.hits = [], set(), []
        self.autofit, self.fit_count = True, -1
        self.had_vehicles = False
        self.press = None
        self.wheeled = 0.0
        self.dirty = True
        self.cam_image, self.cam_box, self.cam_big, self.cam_text = None, None, False, ''
        self.controls = []        # what can be clicked on the map itself: (x0, y0, x1, y1, name, action)
        self.over = None          # the name of the control under the pointer
        self.cursor = ''          # where the pointer is, as text
        self.coord_item = None
        c.bind('<Configure>', lambda e: self.redraw())
        c.bind('<ButtonPress-1>', self.on_press)
        c.bind('<B1-Motion>', self.on_drag)
        c.bind('<ButtonRelease-1>', self.on_release)
        c.bind('<Double-Button-1>', self.on_double)
        c.bind('<MouseWheel>', self.on_wheel)
        c.bind('<Button-4>', lambda e: self.zoom_at(e.x, e.y, 1))
        c.bind('<Button-5>', lambda e: self.zoom_at(e.x, e.y, -1))
        c.bind('<Motion>', self.on_motion)
        c.bind('<Leave>', self.on_leave)
        for event in RIGHT_CLICK:
            c.bind(event, self.on_menu)

    # view
    def origin(self):
        return round(self.cx - self.canvas.winfo_width() / 2), round(self.cy - self.canvas.winfo_height() / 2)

    def redraw(self):
        self.draw_tiles()
        self.draw_vehicles()

    def set_style(self, name):
        self.v_style.set(name)
        self.tiles.style = name
        self.redraw()

    def toggle_follow(self):
        self.follow.set(not self.follow.get())
        if self.follow.get() and self.snaps:
            self.update(self.snaps, self.selected)
        else:
            self.draw_vehicles()

    def update(self, snaps, selected):
        """Called by the UI tick with fresh vehicle snapshots."""
        self.snaps, self.selected = snaps, selected
        pos = [(v.lat, v.lon) for v in snaps if v.lat is not None]
        # The first vehicle on an empty map: go to it, however the map was moved meanwhile.
        if pos and not self.had_vehicles:
            self.autofit, self.fit_count = True, -1
        self.had_vehicles = bool(pos)
        follow = [to_world(v.lat, v.lon, self.zoom, self.T) for v in snaps
                  if v.inst in selected and v.lat is not None] if self.follow.get() else []
        if follow:
            self.cx = sum(p[0] for p in follow) / len(follow)
            self.cy = sum(p[1] for p in follow) / len(follow)
            self.dirty = True
        # Until the user pans or zooms, keep every vehicle (and its home) in view.
        elif self.autofit and pos and (len(pos) != self.fit_count or not self.in_view(pos)):
            self.fit_count = len(pos)
            self.fit(pos + [v.home for v in snaps if v.home])
        if self.dirty:
            self.draw_tiles()
        self.draw_vehicles()

    def fit(self, pts):
        w = max(50, self.canvas.winfo_width() - 160 * self.s)
        h = max(50, self.canvas.winfo_height() - 160 * self.s)
        for z in range(self.MAX_ZOOM, self.MIN_ZOOM - 1, -1):
            xy = [to_world(la, lo, z, self.T) for la, lo in pts]
            xs, ys = [p[0] for p in xy], [p[1] for p in xy]
            if max(xs) - min(xs) <= w and max(ys) - min(ys) <= h:
                break
        self.zoom = z
        self.cx, self.cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        self.dirty = True

    def in_view(self, pts):
        c, m = self.canvas, 40 * self.s
        w, h = c.winfo_width(), c.winfo_height()
        ox, oy = self.origin()
        for la, lo in pts:
            x, y = to_world(la, lo, self.zoom, self.T)
            if not (m <= x - ox <= w - m and m <= y - oy <= h - m):
                return False
        return True

    def go_to(self, lat, lon):
        """Shows a place, as close as the map opens. The first vehicle to appear still takes the map to itself."""
        self.zoom = self.OPEN_ZOOM
        self.cx, self.cy = to_world(lat, lon, self.zoom, self.T)
        self.redraw()

    def fit_all(self):
        """Fit every vehicle now, and keep doing so until the user pans or zooms."""
        self.autofit, self.fit_count = True, -1
        self.follow.set(False)
        if any(v.lat is not None for v in self.snaps):
            self.update(self.snaps, self.selected)

    def zoom_at(self, x, y, d):
        nz = max(self.MIN_ZOOM, min(self.MAX_ZOOM, self.zoom + d))
        if nz == self.zoom:
            return
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        f = 2.0 ** (nz - self.zoom)
        wx, wy = (self.cx - w / 2 + x) * f, (self.cy - h / 2 + y) * f   # keep the point under the cursor
        self.cx, self.cy = wx - x + w / 2, wy - y + h / 2
        self.zoom = nz
        self.autofit = False
        self.redraw()

    def on_wheel(self, e):
        if IS_MAC:                     # a trackpad sends dozens of these a second, and goes on when let go
            now = time.monotonic()
            if now - self.wheeled < 0.12:
                return
            self.wheeled = now
        self.zoom_at(e.x, e.y, 1 if e.delta > 0 else -1)

    def zoom_by(self, d):
        self.zoom_at(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, d)

    # drawing
    def draw_tiles(self):
        c, T = self.canvas, self.T
        c.delete('tile')
        w, h = c.winfo_width(), c.winfo_height()
        ox, oy = self.origin()
        n = 1 << self.zoom
        self.tiles.begin()
        for ty in range(max(0, oy // T), min(n - 1, (oy + h) // T) + 1):
            for tx in range(ox // T, (ox + w) // T + 1):
                x, y = tx * T - ox, ty * T - oy
                img = self.tiles.get(self.zoom, tx % n, ty)
                if img is not None:
                    c.create_image(x, y, image=img, anchor='nw', tags='tile')
                else:
                    c.create_rectangle(x, y, x + T, y + T, fill=TILE_EMPTY, outline=TILE_LINE, tags='tile')
        c.tag_lower('tile')
        self.dirty = False

    def draw_vehicles(self):
        c, s, z, T = self.canvas, self.s, self.zoom, self.T
        c.delete('veh')
        ox, oy = self.origin()

        def scr(lat, lon):
            x, y = to_world(lat, lon, z, T)
            return x - ox, y - oy
        shown = [v for v in self.snaps if v.lat is not None]
        for v in shown:
            if len(v.trail) > 1:
                pts = []
                for p in v.trail:
                    pts.extend(scr(*p))
                c.create_line(pts, fill=v.color, width=2 * s, tags='veh')
        for v in shown:
            if v.home:
                x, y = scr(*v.home)
                r = 7 * s
                c.create_oval(x - r, y - r, x + r, y + r, outline=v.color, width=1.5 * s, fill=INK, tags='veh')
                c.create_text(x, y, text='H', fill=v.color, font=self.small, tags='veh')
        self.hits = []
        for v in shown:
            x, y = scr(v.lat, v.lon)
            self.hits.append((v.inst, x, y))
            sel = v.inst in self.selected
            if sel:
                r = 18 * s
                c.create_oval(x - r, y - r, x + r, y + r, outline='#ffffff', width=1.5 * s, tags='veh')
            a = math.radians(v.hdg)
            ca, sa = math.cos(a), math.sin(a)
            poly = []
            for dx, dy in ((0, -13), (8, 9), (0, 4), (-8, 9)):   # arrow pointing north, rotated to heading
                dx, dy = dx * s, dy * s
                poly += (x + dx * ca - dy * sa, y + dx * sa + dy * ca)
            c.create_polygon(poly, fill=v.color, outline=INK, width=1.5 * s, tags='veh')
            text = '#%d  %s  %s m' % (v.inst, v.mode, fmt(v.alt, 0)) if sel else '#%d' % v.inst
            t = c.create_text(x + 17 * s, y - 15 * s, text=text, anchor='w', font=self.font, fill=TEXT, tags='veh')
            x0, y0, x1, y1 = c.bbox(t)
            b = c.create_rectangle(x0 - 5 * s, y0 - 2 * s, x1 + 5 * s, y1 + 2 * s, fill=INK, outline=v.color,
                                   tags='veh')
            c.tag_lower(b, t)
        self.draw_overlay()
        c.tag_raise('cam')

    def glass(self, x0, y0, x1, y1, fill=INK, border=LINE, opacity=0.84, radius=7, tag='ui'):
        """A see-through plate on the map, for what is drawn over it."""
        img = self.th.panel(x1 - x0, y1 - y0, fill, border, radius, opacity)
        return self.canvas.create_image(int(x0), int(y0), image=img, anchor='nw', tags=tag)

    def draw_overlay(self):
        """The map's own controls and readings. Bottom right: zoom, fit, follow. Bottom left: the scale and the
        kind of map. Top right: the wind. (Top left is the camera's.)"""
        c, s, th = self.canvas, self.s, self.th
        c.delete('ui')
        self.controls, self.coord_item = [], None
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 * s or h < 60 * s:
            return
        m, bh, gap = int(10 * s), int(28 * s), int(6 * s)

        def chip(x, y, text, name, action, on=False, right=False, width=None, font=None):
            """A button at x (its left edge, or its right one), y its top; returns where the next one goes."""
            font = font or th.font
            cw = int(width or font.measure(text) + 22 * s)
            x0 = x - cw if right else x
            hot = self.over == name
            fill, edge, fg = (SELECT_BG, SELECT, '#ffffff') if on else (FIELD, EDGE, TEXT) if hot else (INK, LINE, TEXT)
            self.glass(x0, y, x0 + cw, y + bh, fill, edge, 0.95 if on or hot else 0.84)
            c.create_text(x0 + cw / 2, y + bh / 2, text=text, font=font, fill=fg, tags='ui')
            self.controls.append((x0, y, x0 + cw, y + bh, name, action))
            return x0 - gap if right else x0 + cw + gap

        # whose map this is, along the bottom
        t = c.create_text(w - m, h - int(5 * s), text=MAP_STYLES[self.tiles.style], anchor='se', font=self.small,
                          fill=DIM, tags='ui')
        x0, y0, x1, y1 = c.bbox(t)
        c.tag_lower(self.glass(x0 - 6 * s, y0 - 2 * s, x1 + 6 * s, y1 + 2 * s, INK, None, 0.72, 5), t)
        row = y0 - int(8 * s) - bh

        # zoom, fit, follow: bottom right
        x = chip(w - m, row, '+', 'in', lambda: self.zoom_by(1), right=True, width=bh, font=th.title)
        x = chip(x, row, '\u2013', 'out', lambda: self.zoom_by(-1), right=True, width=bh, font=th.title)
        x = chip(x, row, 'Fit all', 'fit', self.fit_all, right=True)
        x = chip(x, row, 'Follow selected' if w > 560 * s else 'Follow', 'follow', self.toggle_follow,
                 on=self.follow.get(), right=True)

        # the scale: the longest 1/2/5 x 10^k metres that fits in ~110 px; and where the pointer is
        lat, _ = from_world(self.cx, self.cy, self.zoom, self.T)
        mpp = 156543.03392 * 256 / self.T * math.cos(math.radians(lat)) / (1 << self.zoom)
        target = 110 * s * mpp
        k = 10 ** math.floor(math.log10(target))
        metres = max(d * k for d in (1, 2, 5) if d * k <= target)
        bar = metres / mpp
        wide = int(bar + 20 * s)
        place = th.figure_small.measure('-000.000000, -000.000000') + int(18 * s)
        left = m + wide + (gap + place if self.cursor else 0)
        if left + gap > x and self.cursor:           # no room for the pointer's place beside the buttons
            left -= gap + place
        y = row if left + gap <= x else row - bh - gap
        self.glass(m, y, m + wide, y + bh)
        bx, by = m + 10 * s, y + bh - 7 * s
        c.create_line(bx, by - 4 * s, bx, by, bx + bar, by, bx + bar, by - 4 * s, fill=TEXT, width=1.5 * s, tags='ui')
        c.create_text(bx + bar / 2, y + 9 * s, text='%g km' % (metres / 1000) if metres >= 1000 else '%g m' % metres,
                      font=th.figure_small, fill=TEXT, tags='ui')
        if self.cursor and left > m + wide:
            px0 = m + wide + gap
            self.glass(px0, y, px0 + place, y + bh)
            self.coord_item = c.create_text(px0 + place / 2, y + bh / 2, text=self.cursor, font=th.figure_small,
                                            fill=DIM, tags='ui')

        # the kind of map, above the scale
        y -= bh + gap
        names = list(MAP_STYLES)
        widths = [int(th.font.measure(n) + 22 * s) for n in names]
        self.glass(m, y, m + sum(widths), y + bh)
        x = m
        for name, cw in zip(names, widths):
            chosen, hot = name == self.tiles.style, self.over == 'map ' + name
            if chosen or hot:
                self.glass(x + 2 * s, y + 2 * s, x + cw - 2 * s, y + bh - 2 * s, FIELD, EDGE if chosen else None,
                           1.0 if chosen else 0.6, 5)
            c.create_text(x + cw / 2, y + bh / 2, text=name, font=th.font, fill=TEXT if chosen or hot else DIM, tags='ui')
            self.controls.append((x, y, x + cw, y + bh, 'map ' + name, lambda n=name: self.set_style(n)))
            x += cw

        if self.tiles.online is False:
            text = 'Offline: only the map already loaded shows'
            tw = int(th.font.measure(text) + 24 * s)
            self.glass((w - tw) / 2, m, (w + tw) / 2, m + bh, INK, CAUTION, 0.9)
            c.create_text(w / 2, m + bh / 2, text=text, font=th.font, fill=CAUTION, tags='ui')
        self.draw_wind()

    def draw_wind(self):
        """The wind, top right: the arrow points the way the air moves. A click opens the wind's settings."""
        wind = self.app.wind
        if not wind.known:
            return
        c, s, th = self.canvas, self.s, self.th
        w = c.winfo_width()
        r, m = int(26 * s), int(10 * s)
        cx, cy = w - m - r, m + r
        hot = self.over == 'wind'
        c.create_image(cx - r, cy - r, image=th.panel(2 * r, 2 * r, FIELD if hot else INK, EDGE if hot else LINE, 26, 0.86),
                       anchor='nw', tags='ui')
        c.create_text(cx, cy - r + 8 * s, text='N', fill=DIM, font=self.small, tags='ui')
        calm = wind.now_speed < 0.05
        if not calm:
            a = math.radians(wind.now_dir + 180)
            dx, dy = math.sin(a) * r * 0.6, -math.cos(a) * r * 0.6
            c.create_line(cx - dx, cy - dy, cx + dx, cy + dy, arrow='last', fill=SELECT, width=3 * s,
                          arrowshape=(10 * s, 12 * s, 5 * s), tags='ui')
        text = 'calm' if calm else '%03d\u00b0  %.1f m/s' % (round(wind.now_dir) % 360, wind.now_speed)
        tw = int(th.figure_small.measure('000\u00b0  00.0 m/s') + 16 * s)
        y = cy + r + int(5 * s)
        self.glass(w - m - tw, y, w - m, y + 20 * s, INK, None, 0.8, 5)
        c.create_text(w - m - tw / 2, y + 10 * s, text=text, font=th.figure_small, fill=TEXT, tags='ui')
        self.controls.append((cx - r, cy - r, cx + r, y + 20 * s, 'wind', lambda: self.app.show_section(self.app.wind_sec)))

    # the camera's picture, top left
    def camera_width(self):
        """Pixels across the camera's picture in the map's corner (a click on it makes it large or small): as much
        as the map has room for, beside the wind and above its own controls."""
        c, s = self.canvas, self.s
        room = c.winfo_width() - 26 * s - (72 * s if self.app.wind.known else 0)
        tall = (c.winfo_height() - 150 * s) * 4 / 3
        return int(max(120 * s, min((640 if self.cam_big else 320) * s, room, tall)))

    def draw_camera(self, image, text=''):
        """The camera's picture in the top-left corner, with a line of text under it. None takes it away."""
        c, s = self.canvas, self.s
        c.delete('cam')
        self.cam_image, self.cam_box, self.cam_text = image, None, text
        if image is None:
            return
        pad, cap = int(4 * s), int(22 * s)
        x, y, w, h = int(10 * s) + pad, int(10 * s) + pad, image.width(), image.height()
        self.cam_box = (x - pad, y - pad, x + w + pad, y + h + cap + pad)
        self.glass(*self.cam_box, fill=INK, border=EDGE if self.over == 'camera' else LINE, opacity=0.94, radius=8,
                   tag='cam')
        c.create_image(x, y, image=image, anchor='nw', tags='cam')
        c.create_text(x + 4 * s, y + h + cap / 2 + 2 * s, text=text, anchor='w', font=self.small, fill=TEXT, tags='cam')
        hint = 'Click for smaller' if self.cam_big else 'Click for larger'
        if self.small.measure(text + hint) + 30 * s < w:
            c.create_text(x + w - 4 * s, y + h + cap / 2 + 2 * s, text=hint, anchor='e', font=self.small, fill=FAINT,
                          tags='cam')

    # mouse
    def control_at(self, x, y):
        for x0, y0, x1, y1, name, action in self.controls:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name, action
        b = self.cam_box
        if b and b[0] <= x <= b[2] and b[1] <= y <= b[3]:
            return 'camera', self.toggle_camera_size
        return None, None

    def toggle_camera_size(self):
        self.cam_big = not self.cam_big

    def on_press(self, e):
        self.canvas.focus_set()
        name, _ = self.control_at(e.x, e.y)
        self.press = [e.x, e.y, self.cx, self.cy, False, name]

    def on_drag(self, e):
        if not self.press or self.press[5]:
            return
        x0, y0, cx, cy, moved, _ = self.press
        if not moved and abs(e.x - x0) + abs(e.y - y0) > 3:
            self.press[4] = True
            self.autofit = False
            self.follow.set(False)
        if self.press[4]:
            self.cx, self.cy = cx - (e.x - x0), cy - (e.y - y0)
            self.redraw()

    def on_release(self, e):
        press, self.press = self.press, None
        if not press:
            return
        if press[5]:                      # a control: it acts if the button comes up on it too
            name, action = self.control_at(e.x, e.y)
            if name == press[5]:
                action()
                self.draw_vehicles()
        elif not press[4]:
            ctrl = bool(e.state & ADD_KEY)
            inst = self.vehicle_at(e.x, e.y)
            if inst is not None:
                self.app.select_vehicle(inst, toggle=ctrl)
            elif not ctrl:
                self.app.select_vehicle(None)

    def vehicle_at(self, x, y):
        hit = min(self.hits, key=lambda h: (h[1] - x) ** 2 + (h[2] - y) ** 2, default=None)
        return hit[0] if hit and (hit[1] - x) ** 2 + (hit[2] - y) ** 2 <= (18 * self.s) ** 2 else None

    def on_double(self, e):
        """A second click soon after the first. On the bare map it zooms in; on a control or a vehicle it is one
        more click (Tk otherwise keeps it from them, and + pressed twice would zoom once)."""
        if self.control_at(e.x, e.y)[0] is None and self.vehicle_at(e.x, e.y) is None:
            self.zoom_at(e.x, e.y, 1)
        else:
            self.on_press(e)

    def on_menu(self, e):
        """Right-click on a vehicle: select it (unless it already is) and offer the vehicle menu."""
        inst = self.vehicle_at(e.x, e.y)
        if inst is not None:
            if inst not in self.app.roster.chosen:
                self.app.select_vehicle(inst)
            self.app.popup_menu(e)

    def on_motion(self, e):
        ox, oy = self.origin()
        lat, lon = from_world(ox + e.x, oy + e.y, self.zoom, self.T)
        first, self.cursor = not self.cursor, '%.6f, %.6f' % (lat, lon)
        name, _ = self.control_at(e.x, e.y)
        if name != self.over or first:
            self.over = name
            self.canvas.configure(cursor='hand2' if name else '')
            self.draw_vehicles()
            if self.cam_image is not None:
                self.draw_camera(self.cam_image, self.cam_text)
        elif self.coord_item:
            self.canvas.itemconfigure(self.coord_item, text=self.cursor)

    def on_leave(self, _e=None):
        if self.over or self.cursor:
            self.over, self.cursor = None, ''
            self.canvas.configure(cursor='')
            self.draw_vehicles()


class Roster:
    """The vehicles, one strip each in the colour it has on the map: its number, what it is and what it is doing,
    then how high, how fast, how much battery and what GPS. The strips are one line where there is the width for
    it and two where there isn't. Click to select; Ctrl or Shift for several; right-click for more."""

    def __init__(self, parent, app):
        self.app, self.th = app, app.theme
        self.s = s = app.scale
        self.frame = ttk.Frame(parent, style='Well.TFrame', padding=int(4 * s))
        self.canvas = c = tk.Canvas(self.frame, bg=WELL, highlightthickness=0, borderwidth=0, height=int(108 * s),
                                    width=int(200 * s), takefocus=True)
        c.pack(fill='both', expand=True)
        self.rows = []              # Snaps, by instance
        self.chosen = set()         # the selected instances
        self.anchor = None          # where a Shift-click's range starts
        self.top = 0                # pixels scrolled
        self.over = None            # the instance under the pointer
        self.note = None            # (headline, line under it) for when there are no vehicles
        self.grab = None
        c.bind('<Configure>', lambda e: self.draw())
        c.bind('<ButtonPress-1>', self.on_press)
        c.bind('<B1-Motion>', self.on_drag)
        c.bind('<ButtonRelease-1>', lambda e: setattr(self, 'grab', None))
        for event in RIGHT_CLICK:
            c.bind(event, self.on_menu)
        c.bind('<MouseWheel>', lambda e: self.scroll(-3 if e.delta > 0 else 3))
        c.bind('<Button-4>', lambda e: self.scroll(-3))
        c.bind('<Button-5>', lambda e: self.scroll(3))
        c.bind('<Motion>', self.on_motion)
        c.bind('<Leave>', lambda e: self.on_motion(None))
        c.bind('<Up>', lambda e: self.step(-1, e))
        c.bind('<Down>', lambda e: self.step(1, e))
        c.bind('<Command-a>' if IS_MAC else '<Control-a>', lambda e: self.select(v.inst for v in self.rows))
        c.bind('<Escape>', lambda e: self.select(()))

    # what is selected
    def selection(self):
        return sorted(self.chosen)

    def select(self, insts, see=False):
        """Selects these instances and no others."""
        have = {v.inst for v in self.rows}
        chosen = {i for i in insts if i in have}
        if see and chosen:
            self.see(min(chosen))
        if chosen != self.chosen:
            self.chosen = chosen
            self.draw()
            self.app.on_select()

    def toggle(self, inst):
        self.select(self.chosen ^ {inst})

    # rows
    def set(self, snaps, note=None):
        """The vehicles as they are now: called with every tick."""
        self.rows, self.note = snaps, note
        have = {v.inst for v in snaps}
        if not self.chosen <= have:             # a selected vehicle is gone
            self.chosen &= have
            self.app.on_select()
        self.draw()

    def metrics(self):
        """(one line?, a row's height, the step from one row to the next), for the width there is."""
        s = self.s
        one = self.canvas.winfo_width() >= 590 * s
        height = int((30 if one else 50) * s)
        return one, height, height + int(3 * s)

    def scroll(self, rows=0, to=None):
        _, _, step = self.metrics()
        most = max(0, len(self.rows) * step - self.canvas.winfo_height())
        top = min(most, max(0, self.top + rows * step if to is None else to))
        if top != self.top:
            self.top = top
            self.draw()

    def see(self, inst):
        _, height, step = self.metrics()
        n = next((n for n, v in enumerate(self.rows) if v.inst == inst), None)
        if n is not None:
            if n * step < self.top:
                self.scroll(to=n * step)
            elif n * step + height > self.top + self.canvas.winfo_height():
                self.scroll(to=n * step + height - self.canvas.winfo_height())

    def row_at(self, y):
        _, height, step = self.metrics()
        n = int((y + self.top) // step)
        return self.rows[n] if 0 <= n < len(self.rows) and (y + self.top) % step < height else None

    # mouse and keys
    def on_press(self, e):
        c = self.canvas
        c.focus_set()
        _, _, step = self.metrics()
        if len(self.rows) * step > c.winfo_height() and e.x >= c.winfo_width() - 12 * self.s:
            self.grab = e.y            # the scroll bar
            return self.on_drag(e)
        v = self.row_at(e.y)
        if v is None:
            return
        if e.state & 0x1 and self.anchor is not None:        # Shift: everything from the anchor to here
            insts = [r.inst for r in self.rows]
            if self.anchor in insts:
                a, b = sorted((insts.index(self.anchor), insts.index(v.inst)))
                return self.select(insts[a:b + 1])
        self.anchor = v.inst
        if e.state & ADD_KEY:
            self.toggle(v.inst)
        else:
            self.select((v.inst,))

    def on_drag(self, e):
        if self.grab is None:
            return
        _, _, step = self.metrics()
        h = self.canvas.winfo_height()
        self.scroll(to=int((len(self.rows) * step) * e.y / max(1, h) - h / 2))

    def on_menu(self, e):
        v = self.row_at(e.y)
        if v is not None:
            if v.inst not in self.chosen:
                self.select((v.inst,))
            self.app.popup_menu(e)

    def on_motion(self, e):
        v = self.row_at(e.y) if e is not None else None
        over = v.inst if v is not None else None
        if over != self.over:
            self.over = over
            self.draw()

    def step(self, by, e=None):
        if not self.rows:
            return
        insts = [v.inst for v in self.rows]
        at = insts.index(self.anchor) if self.anchor in insts else (-1 if by > 0 else len(insts))
        at = min(len(insts) - 1, max(0, at + by))
        self.anchor = insts[at]
        self.select((insts[at],), see=True)

    # drawing
    def draw(self):
        c, s, th = self.canvas, self.s, self.th
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        if w < 20:
            return
        if not self.rows:
            head, line = self.note or ('No vehicles are running', 'Choose a vehicle and its home above, then Start.')
            c.create_text(w / 2, h / 2 - 9 * s, text=head, font=th.strong, fill=DIM)
            c.create_text(w / 2, h / 2 + 10 * s, text=line, font=th.small, fill=FAINT, width=w - 20 * s, justify='center')
            return
        one, height, step = self.metrics()
        total = len(self.rows) * step
        self.top = min(self.top, max(0, total - h))
        bar = int(8 * s) if total > h else 0
        right = w - bar
        first = self.top // step
        for n in range(first, min(len(self.rows), first + h // step + 2)):
            self.strip(self.rows[n], n * step - self.top, right, height, one)
        if bar:
            a, b = self.top / total * h, (self.top + h) / total * h
            c.create_rectangle(w - bar + 2 * s, a + 1, w - 1, b - 1, fill=EDGE if self.grab is not None else LINE,
                               outline='')

    def strip(self, v, y, w, height, one):
        c, s, th = self.canvas, self.s, self.th
        picked = v.inst in self.chosen
        fill = SELECT_BG if picked else ui.mix(WELL, FIELD, 0.75 if v.inst == self.over else 0.4)
        c.create_rectangle(0, y, w, y + height, fill=fill, outline=SELECT if picked else '', width=1)
        c.create_rectangle(0, y, 5 * s, y + height, fill=v.color, outline='')
        y1 = y + (height / 2 if one else 15 * s)             # the first line's middle
        x = 15 * s
        c.create_text(x, y1, text=str(v.inst), anchor='w', font=th.big, fill=TEXT)
        x += max(th.big.measure('00'), th.big.measure(str(v.inst))) + 9 * s
        c.create_text(x, y1 + s, text=v.type, anchor='w', font=th.font, fill=TEXT)
        x += th.font.measure(v.type) + 8 * s
        quiet = DIM if picked else FAINT
        c.create_text(x, y1 + s, text='sysid %d' % v.sysid, anchor='w', font=th.small, fill=quiet)
        x += th.small.measure('sysid 000') + 10 * s

        # how high, how fast, how much battery, what GPS: under the first line, or after it. The columns are as wide
        # as their usual figures; the GPS ends where the strip does, and the voltage goes if there is no room for it.
        gps = GPS_FIX[v.fix] if v.fix < len(GPS_FIX) else str(v.fix)
        sats = '%d sats' % v.sats if v.fix > 1 else ''
        num, sml = th.figure.measure, th.figure_small.measure
        y2, last = y1 if one else y + 36 * s, w - 10 * s
        widths = [num('888.8') + sml('m') + 14 * s, num('88.8') + sml('m/s') + 14 * s,
                  31 * s + num('100%') + sml('88.8 V') + 16 * s]
        gps_wide = num('RTK') + sml('88 sats') + 4 * s
        if one:
            mx = last - gps_wide - sum(widths)
        else:
            mx = 15 * s
            spare = (last - gps_wide - mx - sum(widths)) / 3.0            # spread over the strip's width
            widths = [wd + max(0, min(spare, 30 * s)) for wd in widths]
        end = (mx - 10 * s) if one else last                 # where the first line's own things end

        # armed or not, and the mode: at the end of the first line
        if v.armed:
            pw = th.small.measure('ARMED') + 14 * s
            c.create_rectangle(end - pw, y1 - 9 * s, end, y1 + 9 * s, fill=ui.mix(WELL, CAUTION, 0.2), outline=CAUTION)
            c.create_text(end - pw / 2, y1, text='ARMED', font=th.small, fill=CAUTION)
        else:
            pw = th.small.measure('disarmed')
            c.create_text(end, y1, text='disarmed', anchor='e', font=th.small, fill=quiet)
        end -= pw + 9 * s
        if end - x > th.strong.measure(v.mode or '-'):
            c.create_text(end, y1, text=v.mode or '-', anchor='e', font=th.strong, fill=TEXT)

        right = last
        if sats:
            c.create_text(right, y2 + s, text=sats, anchor='e', font=th.figure_small, fill=DIM)
            right -= sml(sats) + 4 * s
        c.create_text(right, y2, text=gps, anchor='e', font=th.figure, fill=CAUTION if v.fix < 3 else TEXT)
        right -= num(gps) + 8 * s                            # the other readings end before this
        for value, unit, wd in ((fmt(v.alt), 'm', widths[0]), (fmt(v.gs), 'm/s', widths[1])):
            c.create_text(mx, y2, text=value, anchor='w', font=th.figure, fill=TEXT)
            c.create_text(mx + num(value) + 4 * s, y2 + s, text=unit, anchor='w', font=th.figure_small, fill=DIM)
            mx += max(wd, num(value) + sml(unit) + 12 * s)
        if v.batt is not None and mx + 31 * s + num('%d%%' % v.batt) <= right:       # a gauge, and the charge
            colour = GO if v.batt > 50 else CAUTION if v.batt > 20 else STOP
            c.create_rectangle(mx, y2 - 4 * s, mx + 26 * s, y2 + 4 * s, outline=EDGE, fill=WELL)
            c.create_rectangle(mx + 1, y2 - 4 * s + 1, mx + 1 + (26 * s - 2) * max(0, min(100, v.batt)) / 100.0,
                               y2 + 4 * s - 1, outline='', fill=colour)
            c.create_text(mx + 31 * s, y2, text='%d%%' % v.batt, anchor='w', font=th.figure, fill=TEXT)
            mx += 31 * s + num('100%') + 6 * s
        elif v.batt is not None and mx + num('%d%%' % v.batt) <= right:              # or only the charge
            c.create_text(mx, y2, text='%d%%' % v.batt, anchor='w', font=th.figure, fill=TEXT)
            mx += num('100%') + 6 * s
        if v.volt is not None and mx + sml('%.1f V' % v.volt) <= right:
            c.create_text(mx, y2, text='%.1f V' % v.volt, anchor='w', font=th.figure_small, fill=DIM)

# --------------------------------------------------------------------------------------------- app


def dark_title_bar(root):
    """Windows 10 20H1+ / 11: a dark window frame; on Windows 11 in the panel's own grey, whether the window is in
    front or not and whatever accent colour is set, so the title bar and the window are one piece."""
    try:
        import ctypes
        root.update_idletasks()
        hwnd = ctypes.windll.user32.GetParent(root.winfo_id())
        on = ctypes.c_int(1)
        for attr in (20, 19):   # DWMWA_USE_IMMERSIVE_DARK_MODE, and its pre-20H1 number
            if ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(on), ctypes.sizeof(on)) == 0:
                break
        for attr, colour in ((35, PANEL), (34, LINE), (36, TEXT)):    # DWMWA_CAPTION_COLOR, _BORDER_, _TEXT_: 0x00BBGGRR
            value = ctypes.c_uint32(int(colour[5:7] + colour[3:5] + colour[1:3], 16))
            ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(value), ctypes.sizeof(value))
    except Exception:
        pass


Snap = collections.namedtuple('Snap', 'inst sysid color is_plane type mode armed lat lon hdg alt gs '
                                      'volt batt fix sats home trail')


class App:
    def __init__(self, root):
        self.root = root
        self.scale = 1.0 if IS_MAC else root.winfo_fpixels('1i') / 96.0       # macOS scales the whole window itself
        self.events = queue.Queue()
        self.fleet = Fleet(self.events)
        self.launches = []
        self.stopping_all = False
        self.first_inst, self.first_tcp = 0, 'auto'     # the Instance and TCP fields as the user last set them ...
        self.offered = None   # ... and both as next_instance has set them since; None before the first Start
        self.silent = []      # vehicles started here that send ground stations nothing, though they should
        self.fixed = set()    # and those being put right
        self.selected = set()
        self.last = {}
        self.wind = Wind()
        self.wind_t = time.time()
        self.feed = None          # sitl_video.Feed while the camera is on
        self.cam_inst = None      # the vehicle it is on
        self.cam_photo = None
        self.last_msg = ('', '')  # the newest message and its kind, for the Log's heading when it is folded
        atexit.register(self.stop_launches, True)

        root.title('ArduPilot SITL')
        self.set_icon()
        self.theme = ui.Theme(root, self.scale)
        s = self.scale
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry('%dx%d' % (min(sw - 80, 1440 * s), min(sh - 120, 880 * s)))
        root.minsize(int(min(sw, 700 * s)), int(min(sh - 80, 520 * s)))
        if IS_WIN:
            dark_title_bar(root)
        self._build()
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        self.on_select()
        self.tick()

    def set_icon(self):
        """Window and taskbar icon from assets/ (the .ico has every size Windows asks for)."""
        try:
            if IS_WIN:
                self.root.iconbitmap(default=os.path.join(ROOT, 'assets', 'icon.ico'))
            else:
                self.icon = tk.PhotoImage(file=os.path.join(ROOT, 'assets', 'icon.png'))
                self.root.iconphoto(True, self.icon)
        except tk.TclError:
            pass

    # layout
    def _build(self):
        """Three parts. Along the top, what to start and where: a row that wraps. Under it the map, which keeps
        all the room it can, and the panel: the vehicles and what to tell them, then the wind, the camera and
        the log, each of which folds down to its heading. The panel stands beside the map in a wide window and
        lies under it in a tall or narrow one."""
        root, s, th = self.root, self.scale, self.theme
        px = th.px

        def tip(widget, text):
            ui.Tooltip(widget, text, th)
            return widget

        # ---- what to start, and where
        top = ttk.Frame(root, padding=(px(12), px(9), px(12), px(9)))
        top.pack(fill='x')
        launch = self.launch = ui.Flow(top, gap=px(12), rowgap=px(8))
        launch.pack(fill='x')

        def labeled(flow, label, make, unit=None, help=None, **how):
            item = flow.add(ui.Labeled(flow, label, make, unit, gap=px(6)), **how)
            if help:
                tip(item.label, help)
                tip(item.control, help)
            return item.control
        self.v_vehicle = tk.StringVar(value='plane')
        launch.add(ui.Segmented(launch, self.v_vehicle, (('plane', 'Plane'), ('copter', 'Copter')), self.on_vehicle, s))
        self.v_model = tk.StringVar(value=MODELS['plane'][0])
        self.model_cb = labeled(launch, 'Model', lambda f: ttk.Combobox(
            f, textvariable=self.v_model, values=MODELS['plane'], width=10),
            help='The airframe SITL flies. Others than those listed can be typed in.')
        self.v_home = tk.StringVar(value=DEFAULT_HOME)
        home = labeled(launch, 'Home', lambda f: ttk.Combobox(
            f, textvariable=self.v_home, values=read_locations(), width=22), grow=1, most=px(380),
            help='Where the vehicles start: a place from the list, or lat,lon,alt,heading typed in and entered. '
                 'While no vehicle is running the map shows the place you pick.')
        home.bind('<<ComboboxSelected>>', self.on_home)
        home.bind('<Return>', self.on_home)
        self.v_swarm = tk.StringVar(value='1')
        labeled(launch, 'Count', lambda f: ttk.Spinbox(f, from_=1, to=MAX_INSTANCES, textvariable=self.v_swarm, width=4),
                help='How many to start at once: a swarm, lined up ahead of Home.')
        self.options_open = False
        self.options_btn = launch.add(ttk.Button(launch, text='Options', style='Ghost.TButton', compound='right',
                                                 image=th.chevron(DIM, 'down'), command=self.toggle_options))
        self.start_btn = launch.add(ttk.Button(launch, text='Start', style='Go.TButton', command=self.start), right=True)
        self.stop_btn = launch.add(ttk.Button(launch, text='Stop all', style='Stop.TButton', command=self.stop_all),
                                   right=True)
        tip(self.stop_btn, 'Ends every SITL on this computer, whoever started it, so the next Start finds every '
                           'instance and port free.')

        # the rest of what a launch can be told: shown by Options, on rows of their own
        how = {'shown': False}
        self.v_spacing = tk.StringVar(value='10')
        labeled(launch, 'Spacing', lambda f: ttk.Spinbox(f, from_=1, to=1000, textvariable=self.v_spacing, width=5), 'm',
                help='Metres between the vehicles of a swarm.', br=True, **how)
        self.v_speedup = tk.StringVar(value='1')
        labeled(launch, 'Speedup', lambda f: ttk.Spinbox(f, from_=1, to=100, textvariable=self.v_speedup, width=4), 'x',
                help='How many times faster than real time the simulation runs.', **how)
        self.v_inst = tk.StringVar(value='0')
        labeled(launch, 'Instance', lambda f: ttk.Spinbox(f, from_=0, to=MAX_INSTANCES - 1, textvariable=self.v_inst,
                                                          width=4),
                help='The number of the first vehicle started. It sets the vehicle\'s ports and its run folder, and '
                     'moves on by itself to the next free one.', **how)
        # Where a GCS reaches the vehicles started here (the GUI itself uses SERIAL2, 5763+10N).
        self.v_tcp = tk.StringVar(value='auto')
        labeled(launch, 'GCS TCP port', lambda f: ttk.Combobox(f, textvariable=self.v_tcp, width=7,
                                                               values=('auto', '5760', '5800', '6000')),
                help='The TCP port a ground station connects to: the first vehicle\'s, with 10 more for each further '
                     'one of a swarm. auto = 5760 + 10 x instance.', **how)
        self.v_udp = tk.StringVar(value='auto')
        labeled(launch, 'UDP out', lambda f: ttk.Combobox(f, textvariable=self.v_udp, width=17, values=(
            'auto', 'off', '127.0.0.1:14550', '127.0.0.1:14551', '127.0.0.1:14560')),
            help='Where the vehicles send MAVLink over UDP: host:port, or off. auto = 127.0.0.1:14550 '
                 '(+10 x instance for a vehicle started alone).', **how)
        self.v_wipe, self.v_log = tk.BooleanVar(), tk.BooleanVar()
        tip(launch.add(ttk.Checkbutton(launch, text='Reset parameters', variable=self.v_wipe), **how),
            'Starts with the default parameters, wiping the ones the instance saved (-Wipe).')
        tip(launch.add(ttk.Checkbutton(launch, text='Write logs', variable=self.v_log), **how),
            'Writes dataflash logs (.BIN) to the run folder. Off by default: they grow by tens of MB a flight.')
        self.option_items = [it['w'] for it in launch.items if not it['shown']]

        # ---- what is wrong, and a way out of it: there only while something is (see watch_udp)
        self.notice = ttk.Frame(root, padding=(px(12), 0, px(12), px(8)))
        row = ui.Flow(self.notice, gap=px(10), rowgap=px(2))
        row.pack(fill='x')
        self.notice_text = row.add(ttk.Label(row, style='Warn.TLabel'))
        self.notice_why = row.add(ttk.Label(row, style='Dim.TLabel'))
        self.fix_btn = row.add(ttk.Button(row, text='Fix and restart', command=self.fix_udp), right=True)
        self.dismiss_btn = row.add(ttk.Button(row, text='Dismiss', style='Ghost.TButton', command=self.dismiss_udp),
                                   right=True)
        self.notice_row = row
        for w in (self.notice_text, self.notice_why):
            tip(w, 'A parameter saved earlier, SERIAL1_PROTOCOL, has the port that sends MAVLink over UDP do something '
                   'else, so a ground station that waits for the vehicle there hears nothing. The TCP port and this '
                   'window are not affected.')
        tip(self.fix_btn, 'Sets SERIAL1_PROTOCOL back to 2 (MAVLink) and restarts the vehicle, on the ground at Home. '
                          'Its other parameters stay. A vehicle that is armed is left flying.')

        # ---- the map, and the panel beside or under it
        self.split = ui.Split(root, s, self.plan)
        self.split.pack(fill='both', expand=True)
        self.map = MapView(self.split, self)
        panel = self.panel = ttk.Frame(self.split)
        self.col_a, self.col_b = ttk.Frame(panel), ttk.Frame(panel)
        self.col_rule = tk.Frame(panel, background=LINE, width=1)
        self.two_cols, self._fit_job, self._touch, self._opened = None, None, 3, None

        # the vehicles
        head = ttk.Frame(self.col_a, padding=(px(14), px(8), px(8), px(4)))
        head.pack(fill='x')
        ttk.Label(head, text='Vehicles', style='Title.TLabel').pack(side='left')
        self.select_all_btn = ttk.Button(head, text='Select all', style='Ghost.TButton',
                                         command=lambda: self.roster.select(v.inst for v in self.roster.rows))
        self.select_all_btn.pack(side='right')
        self.count_label = ttk.Label(head, style='Dim.TLabel')        # after the button: it is this that gives way
        self.count_label.pack(side='left', fill='x', expand=True, padx=(px(8), px(6)))
        tip(self.count_label, 'How many vehicles are running, and how many launches this window started: closing the '
                              'window stops those, and only those.')
        self.menu = ui.menu(root, th)
        self.menu.add_command(label='Stop vehicle', command=self.cmd_stop_vehicle)

        # ... and what to tell the selected ones. (Packed before the list, so that when the panel is short it is
        # the list that gives way, down to one strip, and not these that are cut off.)
        cmd = ttk.Frame(self.col_a, padding=(px(14), px(8), px(12), px(12)))
        cmd.pack(side='bottom', fill='x')
        self.roster = Roster(self.col_a, self)
        self.roster.frame.pack(fill='both', expand=True, padx=px(12))
        whom = ttk.Frame(cmd)
        whom.pack(fill='x', pady=(0, px(7)))
        stop = ttk.Button(whom, text='Stop vehicle', style='Stop.TButton', command=self.cmd_stop_vehicle)
        stop.pack(side='right')
        tip(stop, 'Ends the selected vehicles\' SITL, leaving the rest of their swarm flying.')
        self.sel_label = ttk.Label(whom, style='Dim.TLabel')
        self.sel_label.pack(side='left', fill='x', expand=True)
        orders = self.orders = ui.Flow(cmd, gap=px(10), rowgap=px(7))
        orders.pack(fill='x')
        mode = ttk.Frame(orders)
        self.v_mode = tk.StringVar(value='GUIDED')
        self.mode_cb = ttk.Combobox(mode, textvariable=self.v_mode, values=COPTER_MENU, state='readonly', width=10)
        self.mode_cb.pack(side='left')
        set_mode = ttk.Button(mode, text='Set mode', command=self.cmd_mode)
        set_mode.pack(side='left', padx=(px(6), 0))
        orders.add(mode)
        tip(self.mode_cb, 'Only modes that fly without sticks are offered: SITL\'s throttle stick rests at minimum.')
        arming = ttk.Frame(orders)
        arm = ttk.Button(arming, text='Arm', command=lambda: self.cmd_arm(True))
        arm.pack(side='left')
        disarm = ttk.Button(arming, text='Disarm', command=lambda: self.cmd_arm(False))
        disarm.pack(side='left', padx=(px(6), 0))
        orders.add(arming)
        take = ttk.Frame(orders)
        takeoff = ttk.Button(take, text='Take off to', command=self.cmd_takeoff)
        takeoff.pack(side='left')
        self.v_alt = tk.StringVar(value='20')
        alt = ttk.Spinbox(take, from_=1, to=1000, textvariable=self.v_alt, width=5)
        alt.pack(side='left', padx=(px(6), px(4)))
        ttk.Label(take, text='m', style='Dim.TLabel').pack(side='left')
        orders.add(take)
        tip(takeoff, 'Copter: GUIDED, arm, take off. Plane: TAKEOFF mode and arm, climbing to this height.')
        self.order_widgets = (self.mode_cb, set_mode, arm, disarm, stop, takeoff, alt)

        # ---- wind
        sec = self.wind_sec = ui.Section(self.col_b, th, 'Wind', on_toggle=self.section_toggled)
        wf = ui.Flow(sec.body, gap=px(8), rowgap=px(8))
        wf.pack(fill='x')
        self.v_wdir, self.v_wspd, self.v_wturb = tk.StringVar(value='0'), tk.StringVar(value='0'), tk.StringVar(value='0')
        for label, var, hi, inc, unit, width, text in (
                ('From', self.v_wdir, 359, 15, '\u00b0', 3, 'Where the wind blows from, in degrees. SITL builds the '
                 'wind up from nothing at the ground to full speed at 60 m.'),
                ('Speed', self.v_wspd, 40, 0.5, 'm/s', 4, None),
                ('Turbulence', self.v_wturb, 10, 0.5, 'm/s', 4, 'SITL\'s own fast turbulence, on top of the wind.')):
            entry = labeled(wf, label, lambda f, var=var, hi=hi, inc=inc, width=width, label=label: ttk.Spinbox(
                f, from_=0, to=hi, increment=inc, textvariable=var, width=width, wrap=label == 'From'), unit, help=text)
            entry.bind('<Return>', lambda e: self.apply_wind())
        wb = ui.Flow(sec.body, gap=px(8), rowgap=px(8))
        wb.pack(fill='x', pady=(px(10), 0))
        self.v_vary = tk.BooleanVar()
        tip(wb.add(ttk.Checkbutton(wb, text='Vary like real wind', variable=self.v_vary, command=self.apply_wind)),
            'Shifts in direction, drifts in speed and gusts every half minute or so.')
        wb.add(ttk.Button(wb, text='Apply', command=self.apply_wind), right=True)
        wb.add(ttk.Button(wb, text='Random', command=self.random_wind), right=True)
        wb.add(ttk.Button(wb, text='Calm', command=self.calm_wind), right=True)
        tip(sec.button, 'The wind every vehicle flies in. Vehicles started later get the same.')

        # ---- camera
        sec = self.cam_sec = ui.Section(self.col_b, th, 'Camera', on_toggle=self.section_toggled)
        cf = ui.Flow(sec.body, gap=px(10), rowgap=px(8))
        cf.pack(fill='x')
        self.cam_btn = cf.add(ttk.Button(cf, text='Start camera', style='Go.TButton', command=self.toggle_camera))
        self.v_cam_mode = tk.StringVar(value=CAMERA_MODES[1])
        cf.add(ui.Segmented(cf, self.v_cam_mode, [(m, m) for m in CAMERA_MODES], self.on_camera_mode, s))
        self.v_cam_fps = tk.StringVar(value='30')
        fps = labeled(cf, 'FPS', lambda f: ttk.Combobox(f, textvariable=self.v_cam_fps, values=CAMERA_FPS,
                                                        state='readonly', width=3), br=True)
        fps.bind('<<ComboboxSelected>>', self.on_camera_fps)
        self.v_cam_port = tk.StringVar(value=str(CAMERA_PORT))
        self.cam_port = labeled(cf, 'Port', lambda f: ttk.Entry(f, textvariable=self.v_cam_port, width=6),
                                help='The RTSP port the camera listens on. It can be changed while the camera is off.')
        noise = self.noise_row = ttk.Frame(cf)          # only an analog picture has a signal to weaken
        ttk.Label(noise, text='Analog noise', style='Dim.TLabel').pack(side='left', padx=(0, px(8)))
        self.v_noise = tk.DoubleVar(value=0.0)
        self.noise_label = ttk.Label(noise, text='0', width=3, anchor='e', style='Dim.TLabel')
        self.noise_label.pack(side='right')
        self.noise_scale = ttk.Scale(noise, from_=0, to=100, variable=self.v_noise, command=self.on_noise,
                                     length=px(150))
        self.noise_scale.pack(side='left', fill='x', expand=True)
        cf.add(noise, grow=1, shown=False)
        af = ui.Flow(sec.body, gap=px(8), rowgap=px(8))
        af.pack(fill='x', pady=(px(10), 0))
        self.v_cam_url = tk.StringVar(value='rtsp://127.0.0.1:%d/video' % CAMERA_PORT)
        url = af.add(ttk.Entry(af, textvariable=self.v_cam_url, state='readonly', width=24), grow=1)
        tip(url, 'Give this address to a ground station\'s video settings or to a player. From another device, put '
                 'this computer\'s address in place of 127.0.0.1.')
        self.copy_btn = af.add(ttk.Button(af, text='Copy', command=self.copy_camera_url, width=6))
        # A line for what the heading has no room to say; it goes when there is nothing to add.
        self.cam_status = ttk.Label(sec.body, style='Small.TLabel', justify='left')
        self.cam_status.bind('<Configure>', lambda e: self.cam_status.configure(wraplength=max(50, e.width - 2)))
        self.camera_says('off', 'The view from the nose of the selected vehicle (or the first one), as RTSP video '
                                'for a ground station or a player.')

        # ---- log: what the vehicles say, and what the launcher prints
        sec = self.log_sec = ui.Section(self.col_b, th, 'Log', on_toggle=self.section_toggled)
        self.v_log_view = tk.StringVar(value='msgs')
        ui.Segmented(sec.tools, self.v_log_view, (('msgs', 'Messages'), ('out', 'Launcher')), self.show_log, s).pack()
        self.log_well = ttk.Frame(sec.body, style='Well.TFrame', padding=px(4))
        self.log_well.pack(fill='both', expand=True)
        self.msgs = self._textbox(th.font)
        self.out = self._textbox(th.mono)
        self.show_log()

        self.sections = [self.wind_sec, self.cam_sec, self.log_sec]
        for n, sec in enumerate(self.sections):
            sec.touched = n + 1          # which goes first when there is no room for all: the wind, then the camera
            sec.pack(fill='both' if sec is self.log_sec else 'x', expand=sec is self.log_sec)
        self.split.set(self.map.frame, panel)
        panel.bind('<Configure>', self.arrange_panel)

    def _textbox(self, font):
        f = ttk.Frame(self.log_well, style='WellBg.TFrame')
        t = tk.Text(f, height=4, width=20, wrap='word', font=font, state='disabled', relief='flat', borderwidth=0,
                    highlightthickness=0, padx=self.theme.px(8), pady=self.theme.px(5), background=WELL, foreground=TEXT,
                    insertbackground=TEXT, selectbackground=ui.mix(WELL, SELECT, 0.35), selectforeground='#ffffff')
        t.follow = True          # stays at the newest line; not while scrolled up by hand

        def look(_e=None):
            t.follow = t.yview()[1] > 0.999

        def drag(*args):
            t.yview(*args)
            look()
        sb = ttk.Scrollbar(f, orient='vertical', command=drag)
        for event in ('<MouseWheel>', '<Button-4>', '<Button-5>', '<B1-Motion>', '<KeyPress>'):
            t.bind(event, lambda e: t.after_idle(look), add='+')
        t.bind('<Configure>', lambda e: t.after_idle(lambda: t.follow and t.see('end')))

        def scrolled(first, last):          # the bar shows only when there is more than fits
            sb.set(first, last)
            if float(first) <= 0.0 and float(last) >= 1.0:
                sb.pack_forget()
            elif not sb.winfo_ismapped():
                sb.pack(side='right', fill='y', pady=self.theme.px(3), before=t)
        t.configure(yscrollcommand=scrolled)
        t.pack(side='left', fill='both', expand=True)
        t.tag_configure('err', foreground=ERR)
        t.tag_configure('warn', foreground=WARN)
        t.tag_configure('dim', foreground=DIM)
        f.text = t
        return t

    def show_log(self):
        """Messages or the launcher's output: whichever the Log's switch says."""
        chosen = self.msgs if self.v_log_view.get() == 'msgs' else self.out
        for t in (self.msgs, self.out):
            if t is chosen:
                t.master.pack(fill='both', expand=True)
            else:
                t.master.pack_forget()

    def camera_says(self, brief, more=''):
        """The camera's state: a few words beside its heading, and a line in its section if there is more to say."""
        self.cam_sec.say(brief)
        if self.cam_status.cget('text') != more:
            self.cam_status.configure(text=more)
            if more:
                self.cam_status.pack(fill='x', pady=(self.theme.px(9), 0))
            else:
                self.cam_status.pack_forget()
            self.fit_later()

    def toggle_options(self):
        self.options_open = not self.options_open
        for w in self.option_items:
            self.launch.show(w, self.options_open)
        self.options_btn.configure(image=self.theme.chevron(DIM, 'up' if self.options_open else 'down'))

    # how the window's shape arranges it
    def plan(self, w, h):
        """For a map-and-panel area of w x h pixels: (the panel beside the map rather than under it, the panel's
        size across or down, the least and the most it may be dragged to)."""
        s = self.scale
        if w >= 660 * s and w >= 1.15 * h:
            if h < 660 * s and w >= 1500 * s:         # wide and low: room for the panel's two halves side by side
                return True, 800 * s, 680 * s, max(680 * s, w - 320 * s)
            return True, min(470 * s, max(350 * s, 0.31 * w)), 330 * s, max(330 * s, w - 260 * s)
        # under the map, which keeps at least 230 px of height for its own controls
        return False, min(max(310 * s, 0.46 * h), max(200 * s, h - 230 * s)), 200 * s, max(200 * s, h - 150 * s)

    def arrange_panel(self, _e=None):
        """The panel's two halves (the vehicles; wind, camera and log) side by side when it is wide enough for
        both, else one above the other."""
        panel = self.panel
        two = panel.winfo_width() >= 680 * self.scale
        if two != self.two_cols:
            self.two_cols = two
            for w in (self.col_a, self.col_b, self.col_rule):
                w.grid_forget()
            if two:
                self.col_a.grid(row=0, column=0, sticky='nsew')
                self.col_rule.grid(row=0, column=1, sticky='ns')
                self.col_b.grid(row=0, column=2, sticky='nsew')
            else:
                self.col_a.grid(row=0, column=0, sticky='nsew')
                self.col_b.grid(row=1, column=0, sticky='nsew')
            panel.columnconfigure(0, weight=1, uniform='half' if two else '')
            panel.columnconfigure(2, weight=1 if two else 0, uniform='half' if two else '')
            panel.rowconfigure(0, weight=1, minsize=0)
            panel.rowconfigure(1, weight=0, minsize=0)
        self.fit_later(60)         # when the resize pauses: fitting repaints, and at every step of one that drags

    def section_toggled(self, sec, by_user):
        if by_user:
            self._touch += 1
            sec.touched = self._touch
            self._opened = sec if sec.opened else None
            self.fit_later()

    def show_section(self, sec):
        """Opens a section, as if its heading had been clicked."""
        if not sec.opened:
            sec.toggle()

    def fit_later(self, wait=0):
        """fit_panel, as soon as the window is idle, or once nothing has asked for it for wait milliseconds."""
        if self._fit_job is not None:
            self.root.after_cancel(self._fit_job)
        self._fit_job = self.root.after(wait, self.fit_panel) if wait else self.root.after_idle(self.fit_panel)

    def fit_panel(self):
        """Makes the sections fit the panel: folds the ones there is no room for, those left alone longest first
        (the one just opened by hand last of all), and opens them again when there is room."""
        self._fit_job = None
        keep, self._opened = self._opened, None
        panel, secs = self.panel, self.sections
        panel.update_idletasks()
        height = panel.winfo_height()
        if height <= 1 or self.two_cols is None:
            return
        fleet = self.col_a.winfo_reqheight()
        room = height if self.two_cols else height - fleet

        def need():
            panel.update_idletasks()
            return sum(sec.winfo_reqheight() for sec in secs)
        for sec in sorted((x for x in secs if x.opened and x is not keep), key=lambda x: x.touched):
            if need() <= room:
                break
            sec.set(False)
        for sec in sorted((x for x in secs if x.auto and not x.opened), key=lambda x: -x.touched):
            if need() + sec.body.winfo_reqheight() <= room:
                sec.set(True)
        self.log_sec.pack_configure(expand=self.log_sec.opened)
        if not self.two_cols:
            # One column: the vehicles and the log share what is over. When there isn't even room for the folded
            # headings, the vehicles' list gives way, down to one strip.
            least = fleet - int(self.roster.canvas.cget('height')) + self.roster.metrics()[1]
            panel.rowconfigure(0, weight=3, minsize=max(1, min(least, height)))
            panel.rowconfigure(1, weight=2 if self.log_sec.opened else 0,
                               minsize=0 if self.log_sec.opened else min(need(), max(0, height - least)))

    def append(self, text, line, tag=''):
        text.configure(state='normal')
        text.insert('end', line + '\n', tag)
        if int(text.index('end-1c').split('.')[0]) > 4000:
            text.delete('1.0', '1001.0')
        text.configure(state='disabled')
        if text.follow:
            text.see('end')

    def msg(self, line, tag=''):
        self.append(self.msgs, time.strftime('%H:%M:%S  ') + line, tag)
        self.last_msg = (line, tag)

    # launching
    def on_vehicle(self, _e=None):
        models = MODELS[self.v_vehicle.get()]
        self.model_cb['values'] = models
        self.v_model.set(models[0])

    def on_home(self, _e=None):
        """A Home picked from the list, or typed and entered: with no vehicle on the map, the map goes there."""
        place = location_of(self.v_home.get())
        if place and not any(v.lat is not None for v in self.last.values()):
            self.map.go_to(place[0], place[1])

    def busy_instances(self):
        with self.fleet.lock:
            busy = set(self.fleet.links)
        for L in self.launches:
            if L.running:
                busy |= L.insts - L.killed
        return busy

    def next_instance(self):
        """Keeps the Instance field, and a TCP port that was typed in, at the first free one from where the user set
        it: a Start after a vehicle was stopped takes its place, and so its ports, which are the ones a ground
        station waits on. Fields the user has changed since the last Start are left alone."""
        fields = (self.v_inst.get(), self.v_tcp.get())
        if self.offered is None or fields != self.offered or self.stopping_all:
            return
        try:
            swarm = max(1, int(self.v_swarm.get()))
        except ValueError:                 # being typed
            return
        busy = self.busy_instances()
        inst = next((i for i in range(self.first_inst, MAX_INSTANCES - swarm + 1)
                     if not busy & set(range(i, i + swarm))), None)
        tcp = self.first_tcp
        if tcp.isdigit():
            held = {port for L in self.launches if L.running for i, port in L.tcp.items() if i not in L.killed}
            tcp = next((str(p) for p in range(int(tcp), 65536 - 10 * (swarm - 1), 10)
                        if not held & set(range(p, p + 10 * swarm, 10))), None)
        if inst is None or tcp is None:
            return
        self.offered = (str(inst), tcp)
        if fields != self.offered:
            self.v_inst.set(self.offered[0])
            self.v_tcp.set(self.offered[1])

    def start(self):
        if self.stopping_all:
            return
        fields = (self.v_inst.get(), self.v_tcp.get())
        try:
            swarm, inst = int(self.v_swarm.get()), int(self.v_inst.get())
            spacing, speedup = float(self.v_spacing.get()), float(self.v_speedup.get())
            if not (1 <= swarm <= MAX_INSTANCES and inst >= 0 and spacing > 0 and speedup > 0):
                raise ValueError
        except ValueError:
            messagebox.showerror('ArduPilot SITL', 'Swarm must be 1 to 100, Instance 0 or more, '
                                                   'and Spacing and Speedup above 0.', parent=self.root)
            return
        busy = self.busy_instances()
        clash = sorted(set(range(inst, inst + swarm)) & busy)
        if clash:
            free = next((i for i in range(MAX_INSTANCES - swarm + 1) if not set(range(i, i + swarm)) & busy), None)
            if free is None or not messagebox.askyesno(
                    'ArduPilot SITL', 'Instance %s is already running.\n\nStart at instance %d instead?'
                    % (', '.join(map(str, clash)), free), parent=self.root):
                return
            inst = free
        if inst + swarm > MAX_INSTANCES:
            messagebox.showerror('ArduPilot SITL', 'The map watches instances 0 to %d: lower Instance or Swarm.'
                                 % (MAX_INSTANCES - 1), parent=self.root)
            return
        tcp, udp = self.port_settings(swarm)
        if tcp is None:
            return
        taken = taken_ports(range(inst, inst + swarm), int(tcp) if tcp else None)
        if taken and not messagebox.askyesno(
                'ArduPilot SITL', 'Another program holds ports these vehicles need:\n\n%s\n\nThey may not start or '
                'connect. Start anyway?' % '\n'.join('    %s %d  (instance %d, %s)' % t for t in taken),
                parent=self.root):
            return
        vehicle = self.v_vehicle.get()
        cmd = launch_command(vehicle, self.v_model.get().strip(), self.v_home.get().strip() or DEFAULT_HOME, swarm,
                             spacing, speedup, inst, self.v_wipe.get(), self.v_log.get(), tcp, udp)
        try:
            proc = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, **POPEN_KW)
        except OSError as e:
            messagebox.showerror('ArduPilot SITL', 'Could not start %s:\n%s' % (cmd[0], e), parent=self.root)
            return
        label = '%s #%d' % (vehicle, inst) if swarm == 1 else '%s x%d #%d-%d' % (vehicle, swarm, inst, inst + swarm - 1)
        ports = {inst + k: (int(tcp) if tcp else 5760 + 10 * inst) + 10 * k for k in range(swarm)}
        L = Launch(proc, label, set(ports), ports, udp != 'off')
        self.launches.append(L)
        threading.Thread(target=self._pump, args=(L,), daemon=True).start()
        self.append(self.out, '[%s] %s' % (label, subprocess.list2cmdline(cmd)), 'dim')
        self.msg('started %s' % label, 'dim')
        was, self.offered = self.offered or (None, None), fields
        if fields[0] != was[0]:       # the user's own: with nothing running the fields come back to these
            self.first_inst = int(fields[0])
        if fields[1] != was[1]:
            self.first_tcp = fields[1].strip()
        self.next_instance()
        self.map.autofit, self.map.fit_count = True, -1

    def port_settings(self, swarm):
        """The GCS TCP port and UDP out to launch with ('' = launcher default), or (None, None) after an error."""
        tcp = self.v_tcp.get().strip().lower()
        if tcp in ('', 'auto'):
            tcp = ''
        elif not tcp.isdigit() or not 1024 <= int(tcp) <= 65535 - 10 * (swarm - 1):
            messagebox.showerror('ArduPilot SITL', 'GCS TCP port must be auto, or a port from 1024 to %d '
                                 '(each further swarm vehicle takes the port 10 above).' % (65535 - 10 * (swarm - 1)),
                                 parent=self.root)
            return None, None
        udp = self.v_udp.get().strip()
        if udp.lower() in ('', 'auto'):
            udp = ''
        elif udp.lower() in ('off', 'none'):
            udp = 'off'
        else:
            if udp.isdigit():
                udp = '127.0.0.1:' + udp
            m = re.fullmatch(r'[A-Za-z0-9.\-]+:(\d{1,5})', udp)
            if not m or not 1 <= int(m.group(1)) <= 65535:
                messagebox.showerror('ArduPilot SITL', 'UDP out must be auto, off, a port, or host:port '
                                     '(e.g. 127.0.0.1:14550 or 192.168.1.20:14550).', parent=self.root)
                return None, None
        return tcp, udp

    def _pump(self, L):
        ansi = re.compile(r'\x1b\[[0-9;]*m')
        for raw in iter(L.proc.stdout.readline, b''):
            self.events.put(('out', L, ansi.sub('', raw.decode('utf-8', 'replace')).rstrip()))
        self.events.put(('exit', L, L.proc.wait()))

    def stop_all(self):
        """Stop all: ends every SITL process on this computer, not only those started here, and waits until
        they are gone, so the next Start finds every instance and port free."""
        if self.stopping_all:
            return
        self.stopping_all = True
        self.start_btn.configure(state='disabled')
        self.stop_btn.configure(state='disabled')
        self.msg('Stopping every SITL vehicle on this computer ...', 'dim')
        for L in self.launches:
            if L.running:
                L.stopped = True
        threading.Thread(target=self._stop_all, daemon=True).start()

    def _stop_all(self):
        found, left, error = [], [], None
        try:
            found = all_sitl_processes()
            for L in list(self.launches):          # the launchers first, so none starts another vehicle meanwhile
                kill_tree(L.proc)
            left = terminate(found)
            late = [p for p in all_sitl_processes() if p[0] not in {q[0] for q in found}]   # any that slipped in
            found += late
            left += terminate(late)
        except (OSError, subprocess.SubprocessError) as e:
            error = e
        self.fleet.drop_all()
        self.events.put(('stopped_all', found, left, error))

    def stopped_all(self, found, left, error):
        here = tuple(os.path.normcase(os.path.join(p, '')) for p in (ROOT, DATA))
        ended = [p for p in found if p not in left]
        others = sum(1 for _, path in ended if path and not os.path.normcase(path).startswith(here))
        if error:
            self.msg('Stop all could not list the running SITL processes: %s' % error, 'err')
        elif ended:
            self.msg('Stopped %d SITL process%s%s.' % (len(ended), '' if len(ended) == 1 else 'es',
                                                       ' (%d started by other programs)' % others if others else ''))
        else:
            self.msg('No SITL was running.', 'dim')
        if left:
            self.msg("%d SITL process%s could not be stopped (PID %s): another user's, or one that needs admin "
                     'rights to end.' % (len(left), '' if len(left) == 1 else 'es', ', '.join(str(p) for p, _ in left)),
                     'err')
        self.stopping_all = False
        self.next_instance()
        self.start_btn.configure(state='normal')
        self.stop_btn.configure(state='normal')

    def stop_launches(self, wait=False):
        running = [L for L in self.launches if L.running]
        for L in running:
            L.stopped = True
            if wait:
                kill_tree(L.proc)
            else:
                threading.Thread(target=kill_tree, args=(L.proc,), daemon=True).start()
        if wait and running:              # and those that have restarted, which are in no launch's tree any more
            try:
                stop_sitl(set().union(*(L.insts - L.killed for L in running)))
            except (OSError, subprocess.SubprocessError):
                pass

    def on_close(self):
        self.fleet.stopping = True
        if self.feed is not None:
            self.feed.stop()
        self.stop_launches(wait=True)
        trim_tile_cache()
        self.root.destroy()

    # vehicles
    def select_vehicle(self, inst, toggle=False):
        """From the map: selects a vehicle (None: none), or with toggle adds it to or takes it from the selection."""
        if inst is None:
            self.roster.select(())
        elif toggle:
            self.roster.toggle(inst)
        else:
            self.roster.select((inst,), see=True)

    def on_select(self):
        """The selection changed: the commands are for it, so they say whom they go to and offer its modes."""
        self.selected = set(self.roster.chosen)
        planes = {self.last[i].is_plane for i in self.selected if i in self.last}
        if planes == {True}:
            menu = PLANE_MENU
        elif planes == {True, False}:
            menu = tuple(m for m in COPTER_MENU if m in PLANE_MENU)
        else:
            menu = COPTER_MENU
        self.mode_cb['values'] = menu
        if self.v_mode.get() not in menu:
            self.v_mode.set('GUIDED' if 'GUIDED' in menu else menu[0])
        chosen = sorted(self.selected)
        if not chosen:
            text = 'Select a vehicle to command it'
        elif len(chosen) <= 4:
            text = 'To ' + ', '.join('#%d' % i for i in chosen)
        else:
            text = 'To %d vehicles: %s ...' % (len(chosen), ', '.join('#%d' % i for i in chosen[:3]))
        self.sel_label.configure(text=text)
        for w in self.order_widgets:
            if w is self.mode_cb:
                w.state(['!disabled', 'readonly'] if chosen else ['disabled'])
            else:
                w.state(['!disabled'] if chosen else ['disabled'])
        self.map.selected = self.selected
        self.map.draw_vehicles()

    def targets(self):
        chosen = self.roster.selection()
        with self.fleet.lock:
            links = [self.fleet.links[i] for i in chosen
                     if i in self.fleet.links and self.fleet.links[i].vehicle.sysid is not None]
        if not links:
            self.msg('Select one or more vehicles first (in the list or on the map).', 'warn')
        return links

    def cmd_mode(self):
        name = self.v_mode.get()
        for L in self.targets():
            if not L.set_mode(name):
                self.msg('#%d has no %s mode' % (L.inst, name), 'warn')

    def cmd_arm(self, arm):
        for L in self.targets():
            L.command(MAV_CMD_COMPONENT_ARM_DISARM, 1 if arm else 0)

    def cmd_stop_vehicle(self):
        """Ends the selected vehicles' SITL processes, leaving the rest of their swarm running."""
        insts = [L.inst for L in self.targets()]
        if not insts:
            return
        for L in self.launches:
            if L.running and L.insts & set(insts):
                L.killed |= L.insts & set(insts)
                L.stopped = L.insts <= L.killed    # all its vehicles gone: its exit is no error
        threading.Thread(target=self._stop_vehicles, args=(insts,), daemon=True).start()

    def _stop_vehicles(self, insts):
        try:
            ended = stop_sitl(insts)
        except (OSError, subprocess.SubprocessError):
            ended = {}
        for inst in insts:
            if ended.get(inst):
                self.events.put(('note', inst, 'stopped', 'dim'))
            else:
                self.events.put(('note', inst, "not stopped: it wasn't started from this folder "
                                               '(another program runs it?)', 'warn'))

    # vehicles no ground station hears
    def watch_udp(self):
        """Looks whether the vehicles started here send what they are to over UDP. A parameter saved in an earlier
        flight can have that port do something else, and all then looks well in this window, which has its own port,
        while a ground station finds nothing. The notice above the map says so and offers to put it right."""
        udp = set().union(*(L.insts - L.killed for L in self.launches if L.udp and L.running))
        silent, ask, back, now = {}, [], [], time.time()          # silent: {instance: what the port is set to}
        with self.fleet.lock:
            for inst, link in sorted(self.fleet.links.items()):
                v = link.vehicle
                if inst not in udp or v.sysid is None:
                    continue
                if v.udp_boot is None:
                    if now - v.udp_asked > 3:
                        v.udp_asked = now
                        ask.append(link)
                elif v.udp_boot not in MAVLINK_PROTOCOLS:
                    if not v.udp_quiet:
                        silent[inst] = v.udp_boot
                elif inst in self.fixed:
                    self.fixed.discard(inst)
                    back.append(inst)
        for link in ask:
            link.request_param(UDP_PORT_PARAM)
        for inst in back:
            self.msg('#%d sends to ground stations over UDP again' % inst)
        if list(silent) == self.silent:
            return
        for inst, protocol in silent.items():
            if inst not in self.silent:
                self.msg("#%d isn't sending to ground stations: its UDP port is not set to MAVLink (%s, saved earlier, "
                         'is %d). Fix and restart, above the map, puts that right.'
                         % (inst, UDP_PORT_PARAM, protocol), 'warn')
        self.silent = list(silent)
        if not silent:
            self.notice.pack_forget()
            return
        one = len(silent) == 1
        who = ', '.join('#%d' % i for i in silent) if len(silent) <= 4 else '%d vehicles' % len(silent)
        self.notice_text.configure(text="%s %s sending to ground stations" % (who, "isn't" if one else "aren't"))
        self.notice_why.configure(text='%s UDP port is not set to MAVLink' % ('Its' if one else 'Their'))
        self.notice.pack(fill='x', before=self.split)
        self.notice_row.after_idle(self.notice_row.arrange)

    def silent_links(self):
        with self.fleet.lock:
            return [self.fleet.links[i] for i in self.silent if i in self.fleet.links]

    def fix_udp(self):
        for link in self.silent_links():
            self.fixed.add(link.inst)
            link.vehicle.udp_quiet = True
            threading.Thread(target=link.fix_udp, daemon=True).start()
        self.watch_udp()

    def dismiss_udp(self):
        for link in self.silent_links():
            link.vehicle.udp_quiet = True
        self.watch_udp()

    def popup_menu(self, e):
        n = len(self.roster.chosen)
        self.menu.entryconfigure(0, label='Stop vehicle' if n == 1 else 'Stop %d vehicles' % n)
        try:
            self.menu.tk_popup(e.x_root, e.y_root)
        finally:
            self.menu.grab_release()

    def cmd_takeoff(self):
        try:
            alt = float(self.v_alt.get())
            if alt <= 0:
                raise ValueError
        except ValueError:
            self.msg('Takeoff altitude must be a number of metres above 0.', 'warn')
            return
        for L in self.targets():
            threading.Thread(target=L.takeoff, args=(alt,), daemon=True).start()

    # wind
    def apply_wind(self):
        try:
            d, sp, tb = float(self.v_wdir.get()), float(self.v_wspd.get()), float(self.v_wturb.get())
            if sp < 0 or tb < 0:
                raise ValueError
        except ValueError:
            self.msg('Wind: direction, speed and turbulence must be numbers (speed and turbulence 0 or more).', 'warn')
            return
        self.wind.set(d, sp, tb, self.v_vary.get())
        self.push_wind(turbulence=True)
        if sp == 0:
            self.msg('Wind: calm', 'dim')
        else:
            self.msg('Wind: from %03d° at %g m/s%s%s' % (round(d) % 360, sp, ', turbulence %g m/s' % tb if tb else '',
                                                           ', varying' if self.wind.vary else ''), 'dim')

    def random_wind(self):
        speed = min(15.0, max(1.0, random.lognormvariate(math.log(5), 0.5)))   # mostly 3-8 m/s
        self.v_wdir.set(str(random.randrange(0, 360, 5)))
        self.v_wspd.set('%g' % round(speed, 1))
        self.v_wturb.set('%g' % round(speed * random.uniform(0.1, 0.3), 1))
        self.apply_wind()

    def calm_wind(self):
        self.v_wspd.set('0')
        self.v_wturb.set('0')
        self.v_vary.set(False)
        self.apply_wind()

    def push_wind(self, links=None, turbulence=False):
        if links is None:
            with self.fleet.lock:
                links = [L for L in self.fleet.links.values() if L.vehicle.sysid is not None]
        w = self.wind
        for L in links:
            L.set_wind(w.now_dir, w.now_speed, w.turbulence if turbulence else None)

    def wind_from_vehicle(self, name, value):
        """A vehicle's own SIM_WIND_* value: shown until the user sets wind here."""
        if self.wind.active:
            return
        w = self.wind
        w.known = True
        if name == 'SIM_WIND_DIR':
            w.direction = w.now_dir = value % 360
            self.v_wdir.set('%g' % round(w.direction))
        elif name == 'SIM_WIND_SPD':
            w.speed = w.now_speed = value
            self.v_wspd.set('%g' % round(value, 1))
        elif name == 'SIM_WIND_TURB':
            w.turbulence = value
            self.v_wturb.set('%g' % round(value, 1))

    # camera
    def toggle_camera(self):
        if self.feed is not None:
            self.stop_camera()
            return
        port = self.v_cam_port.get().strip()
        if not port.isdigit() or not 1024 <= int(port) <= 65535:
            self.msg('Camera: the port must be a number from 1024 to 65535.', 'warn')
            return
        try:
            import sitl_video
        except ImportError as e:
            self.msg('Camera: a Python package is missing (%s). Install them with:   %s -m pip install numpy moderngl '
                     'av pillow   or run %s without arguments, which does it for you.'
                     % (e, 'py' if IS_WIN else 'python3', 'sitl.ps1' if IS_WIN else 'sitl.sh'), 'err')
            return
        feed = sitl_video.Feed(os.path.join(DATA, '.cache', 'tiles'), int(port), CAMERA_HOST)
        feed.mode, feed.fps = self.v_cam_mode.get(), int(self.v_cam_fps.get())
        feed.noise, feed.want_preview = self.v_noise.get(), True
        feed.rest = location_of(self.v_home.get()) or DEFAULT_CENTER + (0.0,)
        feed.start()
        feed.ready.wait(5)
        if feed.error:
            self.msg('Camera: could not start on port %s: %s' % (port, feed.error), 'err')
            return
        self.feed = feed
        self.cam_btn.configure(text='Stop camera', style='Stop.TButton')
        self.cam_port.state(['disabled'])
        self.v_cam_url.set('rtsp://127.0.0.1:%s/video' % port)
        lan = lan_address()
        self.msg('Camera on: rtsp://127.0.0.1:%s/video%s' % (
            port, '   (from other devices: rtsp://%s:%s/video)' % (lan, port) if lan else ''), 'dim')
        self.camera_tick()

    def stop_camera(self):
        feed, self.feed = self.feed, None
        if feed is None:
            return
        feed.stop()
        feed.join(3)           # until its port is free again, for the next start
        self.camera_on(None)
        self.map.draw_camera(None)
        self.cam_photo = None
        self.cam_btn.configure(text='Start camera', style='Go.TButton')
        self.cam_port.state(['!disabled'])
        self.camera_says('off')

    def camera_on(self, inst):
        """Moves the camera to a vehicle (None: to none), which then sends its attitude and position fast."""
        with self.fleet.lock:
            old, new = self.fleet.links.get(self.cam_inst), self.fleet.links.get(inst)
        if old is not None and old is not new:
            old.watch(None)
        self.cam_inst = inst if new is not None else None
        track = None
        if new is not None and self.feed is not None:
            import sitl_video
            track = sitl_video.Track()
            new.watch(track)
        if self.feed is not None:
            self.feed.track = track

    def update_camera(self, snaps):
        """Every UI tick: which vehicle the camera is on (the first selected one, else the one it was on, else the
        first; with none there is no stream), what the stream is doing, and the wind for its clouds."""
        feed = self.feed
        if feed is None:
            return
        live = {v.inst: v for v in snaps if v.lat is not None}
        chosen = sorted(self.selected & set(live))
        inst = chosen[0] if chosen else self.cam_inst if self.cam_inst in live else min(live, default=None)
        with self.fleet.lock:
            link = self.fleet.links.get(inst)
        if inst != self.cam_inst or (link is not None and link.track is not feed.track):
            self.camera_on(inst)
        if feed.track is not None and inst in live:
            feed.track.home, feed.track.armed = live[inst].home, live[inst].armed
        w = self.wind
        a = math.radians(w.now_dir + 180 if w.known else 70)      # clouds: faster than the wind near the ground
        speed = 2.5 + 1.6 * (w.now_speed if w.known else 0.0)
        feed.wind = (math.sin(a) * speed, math.cos(a) * speed)
        feed.rest = location_of(self.v_home.get()) or feed.rest
        st = feed.status
        if st.get('state') != 'running':
            brief, more = 'starting ...', ''
        elif not st['live'] or self.cam_inst is None:
            brief, more = 'waiting for a vehicle', 'No vehicle running: no stream. It starts with the next vehicle.'
        else:
            n = st['watching']
            brief = '%.0f FPS, %s, on #%d' % (st['fps'], 'nobody watching' if n == 0 else '%d watching' % n,
                                              self.cam_inst)
            more = ''
            if st['online'] is False:
                more = 'Offline: the camera shows only the map already loaded.'
            elif st['loading'] > 60:       # a new place; the few tiles fetched ahead in flight are not worth a word
                more = 'Loading the map ...'
            elif st['light']:
                more = ('No graphics card is used here (%s), so the picture is coarse and slow.'
                        % st['renderer'].split(' (')[0])
        self.camera_says(brief, more)

    def camera_tick(self):
        """Ten times a second while the camera is on: its picture in the corner of the map."""
        feed = self.feed
        if feed is None:
            return
        if not feed.is_alive():
            self.msg('Camera stopped: %s' % (feed.error or 'it ended unexpectedly'), 'err')
            self.stop_camera()
            return
        feed.preview_width = self.map.camera_width()
        p, feed.preview = feed.preview, None
        if not feed.status.get('live') or self.cam_inst is None:      # no vehicle: no picture
            if self.cam_photo is not None:
                self.map.draw_camera(None)
                self.cam_photo = None
        elif p is not None:
            w, h, rgb = p
            self.cam_photo = tk.PhotoImage(data=b'P6 %d %d 255\n' % (w, h) + rgb, format='ppm')
            self.map.draw_camera(self.cam_photo, 'Camera on #%d   %s' % (self.cam_inst, feed.mode))
        self.root.after(100, self.camera_tick)

    def on_camera_mode(self, _e=None):
        mode = self.v_cam_mode.get()
        self.noise_row.master.show(self.noise_row, mode.startswith('Analog'))
        self.fit_later()
        if self.feed is not None:
            self.feed.mode = mode

    def on_camera_fps(self, _e=None):
        if self.feed is not None:
            self.feed.fps = int(self.v_cam_fps.get())

    def on_noise(self, value):
        self.noise_label.configure(text='%d' % round(float(value)))
        if self.feed is not None:
            self.feed.noise = float(value)

    def copy_camera_url(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.v_cam_url.get())
        self.copy_btn.configure(text='Copied')
        self.root.after(1200, lambda: self.copy_btn.configure(text='Copy'))

    # UI loop
    def tick(self):
        try:
            now = time.time()
            if self.wind.active and now - self.wind_t >= 1.0:
                self.wind.step(now - self.wind_t)
                if self.wind.vary:
                    self.push_wind()
                self.wind_t = now
            self.process_events()
            if self.map.tiles.poll():
                self.map.dirty = True
            snaps = self.snapshot()
            self.last = {v.inst: v for v in snaps}
            self.next_instance()
            self.watch_udp()
            self.update_status(snaps)
            self.map.update(snaps, self.selected)
            self.update_camera(snaps)
        finally:
            self.root.after(200, self.tick)

    def snapshot(self):
        out = []
        with self.fleet.lock:
            for inst, link in sorted(self.fleet.links.items()):
                v = link.vehicle
                if v.sysid is None:
                    continue
                out.append(Snap(inst, v.sysid, PALETTE[inst % len(PALETTE)], v.is_plane,
                                MAV_TYPES.get(v.mav_type, 'type %d' % v.mav_type), v.mode_name(), v.armed,
                                v.lat, v.lon, v.hdg, v.alt, v.gs, v.volt, v.batt, v.fix, v.sats, v.home,
                                list(v.trail)))
        return out

    def update_status(self, snaps):
        """The vehicles' strips, and what the headings say: how many vehicles, the wind as it is now, the newest
        message when the log is folded."""
        running = sum(L.running for L in self.launches)
        note = None
        if not snaps and self.stopping_all:
            note = ('Stopping every SITL ...', 'The next Start finds every instance and port free.')
        elif not snaps and running:
            note = ('Starting ...', 'A vehicle shows here when it reports in, about ten seconds after Start.')
        self.roster.set(snaps, note)
        count = '%d' % len(snaps) if snaps else ''
        if running:
            count += '%s%d launch%s from this window' % ('   ' if count else '', running, '' if running == 1 else 'es')
        if self.count_label.cget('text') != count:
            self.count_label.configure(text=count)
        self.select_all_btn.state(['!disabled'] if snaps else ['disabled'])
        w = self.wind
        if not w.known:
            wind = 'not set'
        elif w.now_speed < 0.05:
            wind = 'calm'
        else:
            wind = 'from %03d\u00b0 at %.1f m/s%s' % (round(w.now_dir) % 360, w.now_speed, ', varying' if w.vary else '')
        self.wind_sec.say(wind)
        line, tag = self.last_msg
        self.log_sec.say('' if self.log_sec.opened else line)
        colour = ERR if tag == 'err' else WARN if tag == 'warn' else DIM
        if str(self.log_sec.summary.cget('foreground')) != colour:
            self.log_sec.summary.configure(foreground=colour)

    def process_events(self):
        while True:
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                return
            kind = ev[0]
            if kind == 'out':
                self.append(self.out, '[%s] %s' % (ev[1].label, ev[2]))
            elif kind == 'exit':
                L, code = ev[1], ev[2]
                bad = code != 0 and not L.stopped
                note = 'stopped' if L.stopped else 'exited with code %s' % code
                self.append(self.out, '[%s] %s' % (L.label, note), 'err' if bad else 'dim')
                self.msg('%s %s%s' % (L.label, note, ' (see Launcher output)' if bad else ''), 'err' if bad else 'dim')
            elif kind == 'hello':
                self.msg('#%d connected (sysid %d)' % (ev[1], ev[2]), 'dim')
                with self.fleet.lock:
                    link = self.fleet.links.get(ev[1])
                if link and self.wind.active:      # vehicles started later get the same wind
                    self.push_wind([link], turbulence=True)
                elif link:                         # show the wind it already has (SITL keeps params)
                    for name in ('SIM_WIND_DIR', 'SIM_WIND_SPD', 'SIM_WIND_TURB'):
                        link.request_param(name)
            elif kind == 'param':
                self.wind_from_vehicle(ev[2], ev[3])
            elif kind == 'gone':
                self.msg('#%d disconnected' % ev[1], 'dim')
            elif kind == 'text':
                inst, sev, text = ev[1:]
                self.msg('#%d %s' % (inst, text), 'err' if sev <= 3 else 'warn' if sev == 4 else '')
            elif kind == 'ack':
                inst, cmd, res = ev[1:]
                if cmd == MAV_CMD_SET_MESSAGE_INTERVAL and res == 0:
                    continue
                name = CMD_NAMES.get(cmd, 'Command %d' % cmd)
                result = MAV_RESULTS[res] if res < len(MAV_RESULTS) else 'result %d' % res
                self.msg('#%d %s: %s' % (inst, name, result), '' if res in (0, 5) else 'err')
            elif kind == 'note':
                inst, text, tag = ev[1:]
                self.msg('#%d %s' % (inst, text), tag)
            elif kind == 'stopped_all':
                self.stopped_all(*ev[1:])


def main():
    if '--check' in sys.argv[1:-1]:          # sitl_gui.py --check FILE: how CI tries out the packaged program
        import sitl_check
        sys.exit(sitl_check.run(sys.argv[-1]))
    if IS_WIN:
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)    # crisp text on high-DPI screens
        except Exception:
            pass
        try:   # its own taskbar button and icon, rather than Python's
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)
        except Exception:
            pass
        try:   # dark right-click menus (Tk's are native Windows menus): uxtheme SetPreferredAppMode(ForceDark)
            ctypes.windll.uxtheme[135](2)
            ctypes.windll.uxtheme[136]()   # FlushMenuThemes
        except Exception:
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == '__main__':
    main()
