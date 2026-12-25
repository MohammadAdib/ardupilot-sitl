#!/usr/bin/env python3
"""ArduPilot SITL GUI: start copter/plane vehicles, watch every running SITL instance on a map,
command them, set the simulated wind (steady, random, or varying like real wind), and stream the
view from a vehicle's nose as RTSP video.

    python3 sitl_gui.py          (Windows: py sitl_gui.py, or pyw sitl_gui.py without a console window)

Standard library only: Python 3.8+ with tkinter (Debian, Ubuntu, Raspberry Pi OS: sudo apt install python3-tk).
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
import urllib.error
import urllib.request

try:
    import tkinter as tk
    from tkinter import font as tkfont, messagebox, ttk
except ImportError:
    sys.exit('sitl_gui.py needs tkinter. On Debian, Ubuntu or Raspberry Pi OS: sudo apt install python3-tk')

# Folder with sitl.ps1, copter/, plane/ ...: next to the script, or next to the .exe when
# built with PyInstaller (the Windows installer), whose own files unpack elsewhere.
FROZEN = getattr(sys, 'frozen', False)
ROOT = os.path.dirname(os.path.abspath(sys.executable if FROZEN else __file__))
IS_WIN = sys.platform == 'win32'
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

# Dark theme
BG, PANEL, FIELD, BORDER, HOVER = '#1b1d21', '#212429', '#2a2e35', '#383d45', '#343943'
FG, DIM, ACCENT, ACCENT_HI = '#e4e7eb', '#8d949e', '#2f7cf6', '#4a8ff8'
DANGER, DANGER_HI, ERR, WARN = '#b9372c', '#d0463a', '#ff6b6b', '#f5b942'
MAP_BG, TILE_EMPTY, TILE_LINE = '#15171a', '#1a1c20', '#24272c'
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
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511
CMD_NAMES = {22: 'Takeoff', 176: 'Set mode', 400: 'Arm/disarm', 511: 'Set message interval'}
MAV_RESULTS = ('accepted', 'temporarily rejected', 'denied', 'unsupported', 'failed', 'in progress', 'cancelled')
STREAMS = {33: 5, 1: 1, 24: 1, 242: 0.5}   # telemetry asked of each vehicle: msgid -> Hz
# ... and of the one the camera is on, attitude (30) and position (33) for every picture. A vehicle refuses a rate
# above 0.8 of its loop rate (a plane's is 50 Hz) and keeps the last it accepted, so the rates are asked for in turn.
CAMERA_RATES = (20, 40)
GCS_SYSID, GCS_COMPID = 255, 190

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

    def __init__(self, proc, label, insts):
        self.proc, self.label, self.insts = proc, label, insts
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


POPEN_KW = {'creationflags': subprocess.CREATE_NO_WINDOW} if IS_WIN else {'start_new_session': True}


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


INSTANCE_ARG = re.compile(r'(?:^|\s)(?:-I|--instance)[\s=]+(\d+)(?=\s|$)')


def sitl_pids(inst):
    """PIDs of the SITL process of instance inst that sitl.ps1 / sitl.sh started from this folder.

    Other simulators on the machine (another copy of SITL, a GCS's own) never match: on Windows
    the binary must be this folder's, on Linux the process must run in this folder's runN.
    """
    pids = []
    if IS_WIN:
        query = ("Get-CimInstance Win32_Process -Filter \"Name='ArduCopter.exe' or Name='ArduPlane.exe'\" | "
                 "ForEach-Object { '{0}|{1}|{2}' -f $_.ProcessId, $_.ExecutablePath, $_.CommandLine }")
        out = subprocess.run(['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', query],
                             capture_output=True, text=True, timeout=30,
                             creationflags=subprocess.CREATE_NO_WINDOW).stdout
        here = os.path.normcase(os.path.join(ROOT, ''))
        for line in out.splitlines():
            pid, exe, cmd = (line.split('|', 2) + ['', ''])[:3]
            m = INSTANCE_ARG.search(cmd)
            if pid.isdigit() and m and int(m.group(1)) == inst and os.path.normcase(exe).startswith(here):
                pids.append(int(pid))
    else:
        run_dirs = {os.path.realpath(os.path.join(ROOT, v, 'run%d' % inst)) for v in ('copter', 'plane')}
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                if os.path.realpath(os.readlink('/proc/%s/cwd' % pid)) not in run_dirs:
                    continue
                with open('/proc/%s/cmdline' % pid, 'rb') as f:
                    cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'replace')
            except OSError:
                continue
            m = INSTANCE_ARG.search(cmd)
            if m and int(m.group(1)) == inst:
                pids.append(int(pid))
    return pids


def stop_sitl(inst):
    """Ends one SITL vehicle (not its launch: a swarm's other vehicles keep running). Returns the PIDs ended."""
    pids = sitl_pids(inst)
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)    # on Windows: TerminateProcess
        except OSError:
            pass
    return pids


# ArduPilot SITL binaries (on Windows with .exe and capitals, e.g. ArduCopter.exe).
SITL_NAMES = ('arducopter', 'arducopter-heli', 'arduplane', 'ardurover', 'ardusub', 'antennatracker', 'blimp')
SITL_MODEL_ARG = re.compile(r'(?:^|\s)(?:-M|--model)(?:[\s=]|$)')


def all_sitl_processes():
    """[(pid, path)] of every ArduPilot SITL process on this computer, whoever started it.

    On Linux a process must also carry SITL's -M/--model argument: a Linux flight controller (a Navio,
    say) runs the same binary names for real, and is never touched. On Windows these binaries are SITL.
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
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                with open('/proc/%s/cmdline' % pid, 'rb') as f:
                    argv = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0')]
            except OSError:
                continue
            if os.path.basename(argv[0]).lower() in SITL_NAMES and SITL_MODEL_ARG.search(' '.join(argv)):
                found.append((int(pid), argv[0]))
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
        self.dir = os.path.join(ROOT, '.cache', 'tiles')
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
            data = cached if fresh else self._download(url, path) or cached
            self.done.put((key, to_png(data, self.px)))

    def _download(self, url, path):
        try:
            req = urllib.request.Request(url, headers={'User-Agent': USER_AGENT})
            with urllib.request.urlopen(req, timeout=10) as r:
                data = r.read()
            self.online = True
        except urllib.error.HTTPError:
            self.online = True
            return b''
        except Exception:
            self.online = False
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
    files, folders = [], [os.path.join(ROOT, '.cache', 'tiles')]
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


class MapView:
    MIN_ZOOM, MAX_ZOOM = 2, 19
    OPEN_ZOOM = 16          # how close the map opens, and shows a place it is sent to

    def __init__(self, parent, app):
        self.app = app
        self.s = s = app.scale
        self.T = 512 if s >= 1.5 else 256      # on-screen tile size: retina tiles on high-DPI screens
        self.frame = ttk.Frame(parent)
        bar = ttk.Frame(self.frame, padding=(6, 6, 6, 4))
        bar.pack(fill='x')
        ttk.Button(bar, text='Fit all', command=self.fit_all).pack(side='left')
        ttk.Button(bar, text='+', width=3, command=lambda: self.zoom_by(1)).pack(side='left', padx=(6, 0))
        ttk.Button(bar, text='\u2212', width=3, command=lambda: self.zoom_by(-1)).pack(side='left', padx=(2, 0))
        self.follow = tk.BooleanVar()
        ttk.Checkbutton(bar, text='Follow selected', variable=self.follow).pack(side='left', padx=(12, 0))
        self.v_style = tk.StringVar(value='Satellite')
        cb = ttk.Combobox(bar, textvariable=self.v_style, values=tuple(MAP_STYLES), state='readonly', width=9)
        cb.pack(side='right')
        cb.bind('<<ComboboxSelected>>', self.on_style)
        ttk.Label(bar, text='Map', style='Dim.TLabel').pack(side='right', padx=(12, 4))
        self.coord = ttk.Label(bar, style='Dim.TLabel')
        self.coord.pack(side='right')
        self.canvas = c = tk.Canvas(self.frame, bg=MAP_BG, highlightthickness=0, borderwidth=0)
        c.pack(fill='both', expand=True)
        self.font = tkfont.nametofont('TkDefaultFont').copy()
        self.font.configure(weight='bold')
        self.small = tkfont.nametofont('TkDefaultFont').copy()
        self.small.configure(size=max(7, abs(self.small.cget('size')) - 1))
        self.tiles = TileCache(self.T)
        self.zoom = self.OPEN_ZOOM
        self.cx, self.cy = to_world(*DEFAULT_CENTER, self.zoom, self.T)
        self.snaps, self.selected, self.hits = [], set(), []
        self.autofit, self.fit_count = True, -1
        self.had_vehicles = False
        self.press = None
        self.dirty = True
        self.cam_image, self.cam_box, self.cam_big = None, None, False
        c.bind('<Configure>', lambda e: self.redraw())
        c.bind('<ButtonPress-1>', self.on_press)
        c.bind('<B1-Motion>', self.on_drag)
        c.bind('<ButtonRelease-1>', self.on_release)
        c.bind('<Double-Button-1>', lambda e: self.zoom_at(e.x, e.y, 1))
        c.bind('<MouseWheel>', lambda e: self.zoom_at(e.x, e.y, 1 if e.delta > 0 else -1))
        c.bind('<Button-4>', lambda e: self.zoom_at(e.x, e.y, 1))
        c.bind('<Button-5>', lambda e: self.zoom_at(e.x, e.y, -1))
        c.bind('<Motion>', self.on_motion)
        c.bind('<Button-3>', self.on_menu)

    # view
    def origin(self):
        return round(self.cx - self.canvas.winfo_width() / 2), round(self.cy - self.canvas.winfo_height() / 2)

    def redraw(self):
        self.draw_tiles()
        self.draw_vehicles()

    def on_style(self, _e=None):
        self.tiles.style = self.v_style.get()
        self.redraw()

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
                c.create_oval(x - r, y - r, x + r, y + r, outline=v.color, width=1.5 * s, fill=BG, tags='veh')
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
            c.create_polygon(poly, fill=v.color, outline='#0d0e10', width=1.5 * s, tags='veh')
            text = '#%d  %s  %s m' % (v.inst, v.mode, fmt(v.alt, 0)) if sel else '#%d' % v.inst
            t = c.create_text(x + 16 * s, y - 14 * s, text=text, anchor='w', font=self.font, fill=FG, tags='veh')
            x0, y0, x1, y1 = c.bbox(t)
            b = c.create_rectangle(x0 - 4, y0 - 1, x1 + 4, y1 + 1, fill=BG, outline=v.color, tags='veh')
            c.tag_lower(b, t)
        self.draw_overlay()
        c.tag_raise('cam')

    def draw_overlay(self):
        c, s = self.canvas, self.s
        w, h = c.winfo_width(), c.winfo_height()
        t = c.create_text(w - 6, h - 4, text=MAP_STYLES[self.tiles.style], anchor='se',
                          font=self.small, fill=DIM, tags='veh')
        x0, y0, x1, y1 = c.bbox(t)
        c.tag_lower(c.create_rectangle(x0 - 6, y0 - 2, w, h, fill=BG, outline='', tags='veh'), t)
        # scale bar: the longest 1/2/5 x 10^k metres that fits in ~110 px
        lat, _ = from_world(self.cx, self.cy, self.zoom, self.T)
        mpp = 156543.03392 * 256 / self.T * math.cos(math.radians(lat)) / (1 << self.zoom)
        target = 110 * s * mpp
        k = 10 ** math.floor(math.log10(target))
        m = max(d * k for d in (1, 2, 5) if d * k <= target)
        px = m / mpp
        x, y = 14 * s, h - 14 * s
        c.create_line(x, y - 5 * s, x, y, x + px, y, x + px, y - 5 * s, fill=FG, width=1.5 * s, tags='veh')
        c.create_text(x + px / 2, y - 4 * s, text='%g km' % (m / 1000) if m >= 1000 else '%g m' % m,
                      anchor='s', font=self.small, fill=FG, tags='veh')
        self.draw_wind()

    def draw_wind(self):
        """Wind dial in the top-right corner: the arrow points the way the wind blows."""
        wind = self.app.wind
        if not wind.known:
            return
        c, s = self.canvas, self.s
        r = 28 * s
        cx, cy = c.winfo_width() - r - 16 * s, r + 14 * s
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill=BG, outline=BORDER, width=1.5 * s, tags='veh')
        c.create_text(cx, cy - r + 8 * s, text='N', fill=DIM, font=self.small, tags='veh')
        calm = wind.now_speed < 0.05
        if not calm:
            a = math.radians(wind.now_dir + 180)
            dx, dy = math.sin(a) * r * 0.62, -math.cos(a) * r * 0.62
            c.create_line(cx - dx, cy - dy, cx + dx, cy + dy, arrow='last', fill='#7dd3fc', width=3 * s,
                          arrowshape=(11 * s, 13 * s, 5 * s), tags='veh')
        text = 'calm' if calm else 'from %03d°  %.1f m/s' % (round(wind.now_dir) % 360, wind.now_speed)
        t = c.create_text(c.winfo_width() - 10 * s, cy + r + 8 * s, text=text, anchor='ne', font=self.small,
                          fill=FG, tags='veh')
        x0, y0, x1, y1 = c.bbox(t)
        c.tag_lower(c.create_rectangle(x0 - 5, y0 - 2, x1 + 5, y1 + 2, fill=BG, outline='', tags='veh'), t)

    def camera_width(self):
        """Pixels across the camera's picture in the map's corner (a click on it makes it large or small)."""
        return int(min((640 if self.cam_big else 320) * self.s, self.canvas.winfo_width() - 24 * self.s))

    def draw_camera(self, image, text=''):
        """The camera's picture in the top-left corner, with a line of text under it. None takes it away."""
        c, s = self.canvas, self.s
        c.delete('cam')
        self.cam_image, self.cam_box = image, None
        if image is None:
            return
        x, y, w, h = 10 * s, 10 * s, image.width(), image.height()
        self.cam_box = (x, y, x + w, y + h + 18 * s)
        c.create_rectangle(x - 1, y - 1, x + w, y + h + 18 * s, fill=BG, outline=BORDER, tags='cam')
        c.create_image(x, y, image=image, anchor='nw', tags='cam')
        c.create_text(x + 6 * s, y + h + 9 * s, text=text, anchor='w', font=self.small, fill=DIM, tags='cam')

    # mouse
    def on_press(self, e):
        b = self.cam_box
        if b and b[0] <= e.x <= b[2] and b[1] <= e.y <= b[3]:
            self.cam_big = not self.cam_big
            self.press = None
            return
        self.press = [e.x, e.y, self.cx, self.cy, False]

    def on_drag(self, e):
        if not self.press:
            return
        x0, y0, cx, cy, moved = self.press
        if not moved and abs(e.x - x0) + abs(e.y - y0) > 3:
            self.press[4] = True
            self.autofit = False
            self.follow.set(False)
        if self.press[4]:
            self.cx, self.cy = cx - (e.x - x0), cy - (e.y - y0)
            self.redraw()

    def on_release(self, e):
        if self.press and not self.press[4]:
            ctrl = bool(e.state & 0x4)
            hit = min(self.hits, key=lambda h: (h[1] - e.x) ** 2 + (h[2] - e.y) ** 2, default=None)
            if hit and (hit[1] - e.x) ** 2 + (hit[2] - e.y) ** 2 <= (18 * self.s) ** 2:
                self.app.select_vehicle(hit[0], toggle=ctrl)
            elif not ctrl:
                self.app.select_vehicle(None)
        self.press = None

    def on_menu(self, e):
        """Right-click on a vehicle: select it (unless it already is) and offer the vehicle menu."""
        hit = min(self.hits, key=lambda h: (h[1] - e.x) ** 2 + (h[2] - e.y) ** 2, default=None)
        if hit and (hit[1] - e.x) ** 2 + (hit[2] - e.y) ** 2 <= (18 * self.s) ** 2:
            if str(hit[0]) not in self.app.tree.selection():
                self.app.select_vehicle(hit[0])
            self.app.popup_menu(e)

    def on_motion(self, e):
        ox, oy = self.origin()
        lat, lon = from_world(ox + e.x, oy + e.y, self.zoom, self.T)
        self.coord.configure(text='%.6f, %.6f' % (lat, lon))

# --------------------------------------------------------------------------------------------- app


def apply_dark_theme(root, scale):
    style = ttk.Style(root)
    style.theme_use('clam')   # the native Windows/macOS themes ignore most colour settings
    style.configure('.', background=BG, foreground=FG, fieldbackground=FIELD, bordercolor=BORDER,
                    lightcolor=BORDER, darkcolor=BORDER, troughcolor=PANEL, selectbackground=ACCENT,
                    selectforeground='#ffffff', insertcolor=FG, arrowcolor=FG, focuscolor=BG)
    style.map('.', foreground=[('disabled', DIM)])
    style.configure('Dim.TLabel', foreground=DIM)
    style.configure('TButton', background=FIELD, padding=(10, 3))
    style.map('TButton', background=[('disabled', PANEL), ('pressed', BORDER), ('active', HOVER)])
    style.configure('Accent.TButton', background=ACCENT, foreground='#ffffff', bordercolor=ACCENT)
    style.map('Accent.TButton', background=[('pressed', ACCENT), ('active', ACCENT_HI)])
    style.configure('Danger.TButton', background=DANGER, foreground='#ffffff', bordercolor=DANGER)
    style.map('Danger.TButton', background=[('disabled', PANEL), ('pressed', DANGER), ('active', DANGER_HI)],
              bordercolor=[('disabled', BORDER)], foreground=[('disabled', DIM)])
    style.configure('TCheckbutton', indicatorbackground=FIELD, indicatorforeground='#ffffff',
                    indicatorsize=int(13 * scale))
    style.map('TCheckbutton', background=[('active', BG)], indicatorbackground=[('selected', ACCENT)])
    for w in ('TCombobox', 'TSpinbox', 'TEntry'):
        style.configure(w, fieldbackground=FIELD, background=FIELD, foreground=FG, arrowcolor=FG,
                        arrowsize=int(12 * scale))
        style.map(w, fieldbackground=[('readonly', FIELD), ('disabled', PANEL)], background=[('active', HOVER)],
                  selectbackground=[('readonly', FIELD)], selectforeground=[('readonly', FG)])
    for opt, val in (('background', FIELD), ('foreground', FG), ('selectBackground', ACCENT),
                     ('selectForeground', '#ffffff'), ('borderWidth', 0)):
        root.option_add('*TCombobox*Listbox.' + opt, val)
    style.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=FG, borderwidth=0,
                    rowheight=int(22 * scale))
    style.map('Treeview', background=[('selected', ACCENT)], foreground=[('selected', '#ffffff')])
    style.configure('Treeview.Heading', background=FIELD, foreground=DIM, relief='flat', padding=(4, 2))
    style.map('Treeview.Heading', background=[('active', HOVER)])
    style.configure('TLabelframe', background=BG)
    style.configure('TLabelframe.Label', background=BG, foreground=DIM)
    style.configure('TNotebook', background=BG, tabmargins=(0, 0, 0, 0))
    style.configure('TNotebook.Tab', background=PANEL, foreground=DIM, padding=(12, 4))
    style.map('TNotebook.Tab', background=[('selected', FIELD)], foreground=[('selected', FG)])
    style.configure('TScrollbar', background=FIELD, troughcolor=PANEL, bordercolor=PANEL, arrowcolor=DIM,
                    arrowsize=int(12 * scale))
    style.map('TScrollbar', background=[('active', HOVER)])
    style.configure('TScale', background=ACCENT, troughcolor=FIELD, bordercolor=BORDER, lightcolor=ACCENT,
                    darkcolor=ACCENT, sliderlength=int(16 * scale))
    style.map('TScale', background=[('disabled', BORDER), ('active', ACCENT_HI)],
              lightcolor=[('disabled', BORDER)], darkcolor=[('disabled', BORDER)])
    style.configure('Sash', sashthickness=int(6 * scale), background=BG)
    root.configure(background=BG)


def dark_title_bar(root):
    """Windows 10 20H1+ / 11: dark window frame to match."""
    try:
        import ctypes
        root.update_idletasks()
        hwnd = ctypes.windll.user32.GetParent(root.winfo_id())
        on = ctypes.c_int(1)
        for attr in (20, 19):   # DWMWA_USE_IMMERSIVE_DARK_MODE, and its pre-20H1 number
            if ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(on), ctypes.sizeof(on)) == 0:
                break
    except Exception:
        pass


Snap = collections.namedtuple('Snap', 'inst sysid color is_plane type mode armed lat lon hdg alt gs '
                                      'volt batt fix sats home trail')


class App:
    def __init__(self, root):
        self.root = root
        self.scale = root.winfo_fpixels('1i') / 96.0
        self.events = queue.Queue()
        self.fleet = Fleet(self.events)
        self.launches = []
        self.stopping_all = False
        self.fresh = None     # Instance / TCP fields as they were before this round of launches
        self.selected = set()
        self.last = {}
        self.swatches = {}
        self.wind = Wind()
        self.wind_t = time.time()
        self.feed = None          # sitl_video.Feed while the camera is on
        self.cam_inst = None      # the vehicle it is on
        self.cam_photo = None
        atexit.register(self.stop_launches, True)

        root.title('ArduPilot SITL')
        self.set_icon()
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry('%dx%d' % (min(sw - 80, 1440 * self.scale), min(sh - 120, 880 * self.scale)))
        apply_dark_theme(root, self.scale)
        if IS_WIN:
            dark_title_bar(root)
        self._build()
        root.protocol('WM_DELETE_WINDOW', self.on_close)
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
        root, s = self.root, self.scale
        top = ttk.Frame(root, padding=(8, 8, 8, 4))
        top.pack(fill='x')
        ports = ttk.Frame(root, padding=(8, 0, 8, 4))
        ports.pack(fill='x')

        def field(label, widget, pad=12, parent=top):
            ttk.Label(parent, text=label, style='Dim.TLabel').pack(side='left', padx=(pad, 4))
            widget.pack(side='left')
            return widget
        self.v_vehicle = tk.StringVar(value='plane')
        field('Vehicle', ttk.Combobox(top, textvariable=self.v_vehicle, values=('copter', 'plane'),
                                      state='readonly', width=7), 0).bind('<<ComboboxSelected>>', self.on_vehicle)
        self.v_model = tk.StringVar(value=MODELS['plane'][0])
        self.model_cb = field('Model', ttk.Combobox(top, textvariable=self.v_model, values=MODELS['plane'], width=10))
        self.v_home = tk.StringVar(value=DEFAULT_HOME)
        home = field('Home', ttk.Combobox(top, textvariable=self.v_home, values=read_locations(), width=26))
        home.bind('<<ComboboxSelected>>', self.on_home)
        home.bind('<Return>', self.on_home)
        self.v_swarm = tk.StringVar(value='1')
        field('Swarm', ttk.Spinbox(top, from_=1, to=MAX_INSTANCES, textvariable=self.v_swarm, width=4))
        self.v_spacing = tk.StringVar(value='10')
        field('Spacing m', ttk.Spinbox(top, from_=1, to=1000, textvariable=self.v_spacing, width=5))
        self.v_speedup = tk.StringVar(value='1')
        field('Speedup', ttk.Spinbox(top, from_=1, to=100, textvariable=self.v_speedup, width=4))
        self.v_inst = tk.StringVar(value='0')
        field('Instance', ttk.Spinbox(top, from_=0, to=MAX_INSTANCES - 1, textvariable=self.v_inst, width=4))
        self.v_wipe, self.v_log = tk.BooleanVar(), tk.BooleanVar()
        ttk.Checkbutton(top, text='Wipe', variable=self.v_wipe).pack(side='left', padx=(14, 0))
        ttk.Checkbutton(top, text='Log', variable=self.v_log).pack(side='left', padx=(10, 0))
        self.stop_btn = ttk.Button(top, text='Stop all', style='Danger.TButton', command=self.stop_all)
        self.stop_btn.pack(side='right')
        self.start_btn = ttk.Button(top, text='Start', style='Accent.TButton', command=self.start)
        self.start_btn.pack(side='right', padx=(0, 6))

        # Where a GCS reaches the vehicles started here (the GUI itself uses SERIAL2, 5763+10N).
        self.v_tcp = tk.StringVar(value='auto')
        field('GCS TCP port', ttk.Combobox(ports, textvariable=self.v_tcp, values=('auto', '5760', '5800', '6000'),
                                           width=7), 0, ports)
        ttk.Label(ports, text='first vehicle, +10 per swarm vehicle; auto = 5760 + 10 x instance',
                  style='Dim.TLabel').pack(side='left', padx=(6, 0))
        self.v_udp = tk.StringVar(value='auto')
        field('UDP out', ttk.Combobox(ports, textvariable=self.v_udp, width=18, values=(
            'auto', 'off', '127.0.0.1:14550', '127.0.0.1:14551', '127.0.0.1:14560')), 28, ports)
        ttk.Label(ports, text='host:port, or off; auto = 127.0.0.1:14550 (+10 x instance if alone)',
                  style='Dim.TLabel').pack(side='left', padx=(6, 0))

        self.status = ttk.Label(root, padding=(10, 4), style='Dim.TLabel')
        self.status.pack(side='bottom', fill='x')
        self.paned = ttk.PanedWindow(root, orient='horizontal')
        self.paned.pack(fill='both', expand=True)
        self.map = MapView(self.paned, self)
        self.paned.add(self.map.frame, weight=3)
        side = ttk.Frame(self.paned, padding=(8, 4, 8, 0))
        self.paned.add(side, weight=1)
        self.root.after(150, lambda: self.paned.sashpos(0, max(300, self.root.winfo_width() - int(640 * s))))

        vf = ttk.LabelFrame(side, text=' Vehicles ', padding=6)
        vf.pack(fill='x')
        cols = ('sys', 'type', 'mode', 'armed', 'alt', 'gs', 'batt', 'gps')
        tf = ttk.Frame(vf)
        tf.pack(fill='x')
        self.tree = ttk.Treeview(tf, columns=cols, selectmode='extended', height=6)
        for col, text, width, anchor in (('#0', 'Inst', 58, 'w'), ('sys', 'Sysid', 50, 'center'),
                                         ('type', 'Type', 52, 'w'), ('mode', 'Mode', 96, 'w'),
                                         ('armed', 'Armed', 60, 'w'), ('alt', 'Alt m', 54, 'e'),
                                         ('gs', 'GS m/s', 58, 'e'), ('batt', 'Battery', 96, 'w'),
                                         ('gps', 'GPS', 64, 'w')):
            self.tree.heading(col, text=text, anchor=anchor)
            self.tree.column(col, width=int(width * s), anchor=anchor, stretch=col == 'gps')
        sb = ttk.Scrollbar(tf, orient='vertical', command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')
        self.tree.bind('<<TreeviewSelect>>', self.on_select)
        self.tree.bind('<Button-3>', self.on_tree_menu)
        row = ttk.Frame(vf)
        row.pack(fill='x', pady=(6, 0))
        ttk.Button(row, text='Select all', command=lambda: self.tree.selection_set(self.tree.get_children())
                   ).pack(side='left')
        ttk.Label(row, text='Ctrl/Shift-click for several, or click vehicles on the map; right-click for more',
                  style='Dim.TLabel').pack(side='left', padx=10)
        self.menu = tk.Menu(self.root, tearoff=0, background=PANEL, foreground=FG, activebackground=ACCENT,
                            activeforeground='#ffffff', borderwidth=1)
        self.menu.add_command(label='Stop vehicle', command=self.cmd_stop_vehicle)

        cf = ttk.LabelFrame(side, text=' Command selected vehicles ', padding=6)
        cf.pack(fill='x', pady=(8, 0))
        r1 = ttk.Frame(cf)
        r1.pack(fill='x')
        self.v_mode = tk.StringVar(value='GUIDED')
        self.mode_cb = ttk.Combobox(r1, textvariable=self.v_mode, values=COPTER_MENU, state='readonly', width=12)
        self.mode_cb.pack(side='left')
        ttk.Button(r1, text='Set mode', command=self.cmd_mode).pack(side='left', padx=(6, 0))
        ttk.Button(r1, text='Arm', command=lambda: self.cmd_arm(True)).pack(side='left', padx=(16, 6))
        ttk.Button(r1, text='Disarm', command=lambda: self.cmd_arm(False)).pack(side='left')
        ttk.Button(r1, text='Stop vehicle', style='Danger.TButton', command=self.cmd_stop_vehicle).pack(side='right')
        r2 = ttk.Frame(cf)
        r2.pack(fill='x', pady=(8, 0))
        ttk.Button(r2, text='Takeoff', command=self.cmd_takeoff).pack(side='left')
        ttk.Label(r2, text='to', style='Dim.TLabel').pack(side='left', padx=6)
        self.v_alt = tk.StringVar(value='20')
        ttk.Spinbox(r2, from_=1, to=1000, textvariable=self.v_alt, width=5).pack(side='left')
        ttk.Label(r2, text='m     copter: GUIDED + arm + takeoff,  plane: TAKEOFF mode + arm',
                  style='Dim.TLabel').pack(side='left', padx=6)

        wf = ttk.LabelFrame(side, text=' Wind (all vehicles) ', padding=6)
        wf.pack(fill='x', pady=(8, 0))
        w1 = ttk.Frame(wf)
        w1.pack(fill='x')
        self.v_wdir, self.v_wspd, self.v_wturb = tk.StringVar(value='0'), tk.StringVar(value='0'), tk.StringVar(value='0')
        for label, var, hi, inc, unit, width in (('From', self.v_wdir, 359, 15, '°', 5),
                                                 ('Speed', self.v_wspd, 40, 0.5, 'm/s', 5),
                                                 ('Turbulence', self.v_wturb, 10, 0.5, 'm/s', 4)):
            ttk.Label(w1, text=label, style='Dim.TLabel').pack(side='left', padx=(0 if label == 'From' else 14, 4))
            ttk.Spinbox(w1, from_=0, to=hi, increment=inc, textvariable=var, width=width,
                        wrap=label == 'From').pack(side='left')
            ttk.Label(w1, text=unit, style='Dim.TLabel').pack(side='left', padx=(3, 0))
        w2 = ttk.Frame(wf)
        w2.pack(fill='x', pady=(8, 0))
        self.v_vary = tk.BooleanVar()
        ttk.Checkbutton(w2, text='Vary like real wind (shifts and gusts)', variable=self.v_vary,
                        command=self.apply_wind).pack(side='left')
        ttk.Button(w2, text='Calm', command=self.calm_wind).pack(side='right')
        ttk.Button(w2, text='Random', command=self.random_wind).pack(side='right', padx=6)
        ttk.Button(w2, text='Apply', command=self.apply_wind).pack(side='right')
        ttk.Label(wf, text='From = where the wind blows from.  SITL builds wind up to full speed at 60 m.',
                  style='Dim.TLabel').pack(anchor='w', pady=(6, 0))

        vd = ttk.LabelFrame(side, text=' Camera (video over RTSP) ', padding=6)
        vd.pack(fill='x', pady=(8, 0))
        c1 = ttk.Frame(vd)
        c1.pack(fill='x')
        self.cam_btn = ttk.Button(c1, text='Start camera', command=self.toggle_camera)
        self.cam_btn.pack(side='left')
        self.v_cam_mode = tk.StringVar(value=CAMERA_MODES[1])
        cb = ttk.Combobox(c1, textvariable=self.v_cam_mode, values=CAMERA_MODES, state='readonly', width=13)
        cb.pack(side='left', padx=(8, 0))
        cb.bind('<<ComboboxSelected>>', self.on_camera_mode)
        ttk.Label(c1, text='FPS', style='Dim.TLabel').pack(side='left', padx=(12, 4))
        self.v_cam_fps = tk.StringVar(value='30')
        cb = ttk.Combobox(c1, textvariable=self.v_cam_fps, values=CAMERA_FPS, state='readonly', width=3)
        cb.pack(side='left')
        cb.bind('<<ComboboxSelected>>', self.on_camera_fps)
        ttk.Label(c1, text='Analog noise', style='Dim.TLabel').pack(side='left', padx=(14, 6))
        self.v_noise = tk.DoubleVar(value=0.0)
        self.noise_scale = ttk.Scale(c1, from_=0, to=100, variable=self.v_noise, command=self.on_noise)
        self.noise_scale.pack(side='left', fill='x', expand=True)
        self.noise_scale.state(['disabled'])
        self.noise_label = ttk.Label(c1, text='0', width=4, anchor='e', style='Dim.TLabel')
        self.noise_label.pack(side='left')
        c2 = ttk.Frame(vd)
        c2.pack(fill='x', pady=(8, 0))
        ttk.Label(c2, text='Port', style='Dim.TLabel').pack(side='left', padx=(0, 4))
        self.v_cam_port = tk.StringVar(value=str(CAMERA_PORT))
        self.cam_port = ttk.Entry(c2, textvariable=self.v_cam_port, width=6)
        self.cam_port.pack(side='left')
        self.v_cam_url = tk.StringVar(value='rtsp://127.0.0.1:%d/video' % CAMERA_PORT)
        ttk.Button(c2, text='Copy', command=self.copy_camera_url).pack(side='right')
        ttk.Entry(c2, textvariable=self.v_cam_url, state='readonly').pack(side='left', fill='x', expand=True, padx=8)
        self.cam_status = ttk.Label(vd, style='Dim.TLabel', text='The view from the nose of the selected vehicle '
                                                                 '(or the first one), for a GCS or video player.')
        self.cam_status.pack(anchor='w', pady=(6, 0))

        self.notebook = ttk.Notebook(side)
        self.notebook.pack(fill='both', expand=True, pady=(10, 0))
        self.msgs = self._textbox('Messages', 'TkDefaultFont')
        self.out = self._textbox('Launcher output', 'TkFixedFont')

    def _textbox(self, title, font):
        f = ttk.Frame(self.notebook)
        t = tk.Text(f, height=10, wrap='word', font=font, state='disabled', relief='flat', borderwidth=0,
                    highlightthickness=0, padx=8, pady=6, background=PANEL, foreground=FG, insertbackground=FG,
                    selectbackground=ACCENT, selectforeground='#ffffff')
        sb = ttk.Scrollbar(f, orient='vertical', command=t.yview)
        t.configure(yscrollcommand=sb.set)
        t.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')
        t.tag_configure('err', foreground=ERR)
        t.tag_configure('warn', foreground=WARN)
        t.tag_configure('dim', foreground=DIM)
        self.notebook.add(f, text=title)
        return t

    def append(self, text, line, tag=''):
        at_end = text.yview()[1] > 0.999
        text.configure(state='normal')
        text.insert('end', line + '\n', tag)
        if int(text.index('end-1c').split('.')[0]) > 4000:
            text.delete('1.0', '1001.0')
        text.configure(state='disabled')
        if at_end:
            text.see('end')

    def msg(self, line, tag=''):
        self.append(self.msgs, time.strftime('%H:%M:%S  ') + line, tag)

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
        L = Launch(proc, label, set(range(inst, inst + swarm)))
        self.launches.append(L)
        threading.Thread(target=self._pump, args=(L,), daemon=True).start()
        self.append(self.out, '[%s] %s' % (label, subprocess.list2cmdline(cmd)), 'dim')
        self.msg('started %s' % label, 'dim')
        if self.fresh is None:        # Stop all puts the fields back to these, so Start repeats the same launch
            self.fresh = fields
        self.v_inst.set(str(inst + swarm))
        if tcp:                       # next launch: the ports after these, not the same ones
            self.v_tcp.set(str(int(tcp) + 10 * swarm))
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
        here = os.path.normcase(os.path.join(ROOT, ''))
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
        if self.fresh:
            self.v_inst.set(self.fresh[0])
            self.v_tcp.set(self.fresh[1])
            self.fresh = None
        self.stopping_all = False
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

    def on_close(self):
        self.fleet.stopping = True
        if self.feed is not None:
            self.feed.stop()
        self.stop_launches(wait=True)
        trim_tile_cache()
        self.root.destroy()

    # vehicles
    def select_vehicle(self, inst, toggle=False):
        t = self.tree
        if inst is None:
            t.selection_remove(t.selection())
        elif t.exists(str(inst)):
            if toggle:
                t.selection_toggle(str(inst))
            else:
                t.selection_set(str(inst))
                t.see(str(inst))

    def on_select(self, _e=None):
        self.selected = {int(i) for i in self.tree.selection()}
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
        self.map.selected = self.selected
        self.map.draw_vehicles()

    def targets(self):
        # Read the tree itself: <<TreeviewSelect>> arrives after a programmatic selection change.
        chosen = sorted(int(i) for i in self.tree.selection())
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
        for inst in insts:
            try:
                ended = stop_sitl(inst)
            except (OSError, subprocess.SubprocessError):
                ended = []
            if ended:
                self.events.put(('note', inst, 'stopped', 'dim'))
            else:
                self.events.put(('note', inst, "not stopped: it wasn't started from this folder "
                                               '(another program runs it?)', 'warn'))

    def on_tree_menu(self, e):
        iid = self.tree.identify_row(e.y)
        if iid:
            if iid not in self.tree.selection():
                self.tree.selection_set(iid)
            self.popup_menu(e)

    def popup_menu(self, e):
        n = len(self.tree.selection())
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
        feed = sitl_video.Feed(os.path.join(ROOT, '.cache', 'tiles'), int(port), CAMERA_HOST)
        feed.mode, feed.fps = self.v_cam_mode.get(), int(self.v_cam_fps.get())
        feed.noise, feed.want_preview = self.v_noise.get(), True
        feed.rest = location_of(self.v_home.get()) or DEFAULT_CENTER + (0.0,)
        feed.start()
        feed.ready.wait(5)
        if feed.error:
            self.msg('Camera: could not start on port %s: %s' % (port, feed.error), 'err')
            return
        self.feed = feed
        self.cam_btn.configure(text='Stop camera')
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
        self.cam_btn.configure(text='Start camera')
        self.cam_port.state(['!disabled'])
        self.cam_status.configure(text='Camera off.')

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
            text = 'Starting the camera ...'
        elif not st['live'] or self.cam_inst is None:
            text = 'No vehicle running: no stream. It starts with the next vehicle.'
        else:
            n = st['watching']
            text = '%.0f FPS   \u00b7   %s   \u00b7   on #%d' % (
                st['fps'], 'nobody watching' if n == 0 else '%d watching' % n, self.cam_inst)
            if st['online'] is False:
                text += '   \u00b7   offline: no new map'
            elif st['loading'] > 60:       # a new place; the few tiles fetched ahead in flight are not worth a word
                text += '   \u00b7   loading the map'
        self.cam_status.configure(text=text)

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
        self.noise_scale.state(['!disabled'] if mode.startswith('Analog') else ['disabled'])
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
            self.update_tree(snaps)
            self.map.update(snaps, self.selected)
            self.update_status(snaps)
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

    def swatch(self, color):
        img = self.swatches.get(color)
        if img is None:
            n = int(12 * self.scale)
            img = self.swatches[color] = tk.PhotoImage(width=n, height=n)
            img.put(color, to=(0, 0, n, n))
        return img

    def update_tree(self, snaps):
        t = self.tree
        live = set()
        for v in snaps:
            iid = str(v.inst)
            live.add(iid)
            batt = '' if v.volt is None else '%.1f V' % v.volt + ('' if v.batt is None else '  %d%%' % v.batt)
            gps = GPS_FIX[v.fix] if v.fix < len(GPS_FIX) else str(v.fix)
            vals = (v.sysid, v.type, v.mode, 'ARMED' if v.armed else '', fmt(v.alt), fmt(v.gs), batt,
                    '%s  %d' % (gps, v.sats) if v.fix > 1 else gps)
            if t.exists(iid):
                t.item(iid, values=vals)
            else:
                index = sum(1 for c in t.get_children() if int(c) < v.inst)
                t.insert('', index, iid=iid, text=' %d' % v.inst, image=self.swatch(v.color), values=vals)
        for iid in t.get_children():
            if iid not in live:
                t.delete(iid)

    def update_status(self, snaps):
        running = sum(L.running for L in self.launches)
        tiles =' (offline: no map tiles)' if self.map.tiles.online is False else ''
        self.status.configure(text='%d vehicle%s   \u00b7   %d launch%s running from here%s' % (
            len(snaps), '' if len(snaps) == 1 else 's', running, '' if running == 1 else 'es', tiles))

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
