#!/usr/bin/env python3
"""Tests of the GUI's window and of its tile fetching:   python tests/test_gui.py

Vehicles are made up and nothing is downloaded: no SITL is needed, and none that is running is noticed or
touched. On Windows the window is drawn without being shown. CI runs this before it builds the installer.
"""

import io
import itertools
import math
import os
import socket
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if sys.platform == 'win32':
    import ctypes
    ctypes.windll.shcore.SetProcessDpiAwareness(1)
import tkinter as tk                                                    # noqa: E402
import sitl_gui as g                                                    # noqa: E402
import sitl_net                                                         # noqa: E402

g.SERIAL2_PORT = 5767                                    # a port no SITL listens on
g.TileCache._download = lambda *a: b''                   # no map
g.trim_tile_cache = lambda *a: 0
HOME = (34.174424, -118.480992)
# window sizes in pixels at 100 %: the smallest, usual ones, tall, wide and low
SIZES = ((700, 520), (800, 600), (1000, 640), (1440, 880), (1900, 1100), (720, 1000), (700, 900), (1900, 620), (1100, 520))


class FakeLink:
    """Stands in for a vehicle's Link: stays where it is, and writes down what it is told."""

    def __init__(self, inst, k, calls):
        self.inst, self.calls, self.track = inst, calls, None
        v = self.vehicle = g.Vehicle(inst)
        v.sysid, v.mav_type, v.custom_mode, v.armed, v.home = inst + 1, 2 if k == 2 else 1, 10, k != 3, HOME
        v.lat, v.lon, v.hdg = HOME[0] + 0.002 * math.cos(k), HOME[1] + 0.002 * math.sin(k), 60.0 * k
        v.alt, v.gs, v.volt, v.batt, v.fix, v.sats = 60.0, 19.5, 12.6, 96, 6, 10
        if k == 1:            # readings as wide as they come
            v.alt, v.gs, v.volt, v.batt, v.fix, v.sats = 1234.5, 123.4, 50.4, 100, 5, 24
        elif k == 3:          # and hardly any
            v.volt, v.batt, v.fix = None, None, 0

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        return lambda *a, **k: self.calls.append((self.inst, name) + a)


class Window:
    """The GUI at a display scale, with a made-up fleet of n."""

    def __init__(self, scale=1.0, n=5):
        root = self.root = tk.Tk()
        root.withdraw()
        root.overrideredirect(True)
        root.maxsize(8000, 6000)              # larger than the screen, if need be
        root.update_idletasks()
        if sys.platform == 'win32':           # "cloaked": Windows draws the window but shows it nowhere
            on = ctypes.c_int(1)
            wrapper = ctypes.c_void_p(ctypes.windll.user32.GetParent(root.winfo_id()))
            ctypes.windll.dwmapi.DwmSetWindowAttribute(wrapper, 13, ctypes.byref(on), 4)
        root.tk.call('tk', 'scaling', scale * 96 / 72)
        # as a program starting at this scale finds it: Tk works it out from the scale of the window before
        if sys.platform != 'darwin':
            root.tk.call('font', 'configure', 'TkDefaultFont', '-size', 9)
        self.app, self.calls, self.clock = g.App(root), [], 1000
        for k in range(n):
            self.app.fleet.links[21 + k] = FakeLink(21 + k, k, self.calls)
        root.deiconify()
        self.size(1440, 880)

    def launch(self, insts, **kw):
        """A launch from this window of these instances, as far as the window can tell."""
        class Proc:
            code, pid, poll = None, 0, lambda self: self.code
        L = g.Launch(Proc(), 'made up', set(insts), {i: 5760 + 10 * i for i in insts}, **kw)
        self.app.launches.append(L)
        return L

    def settle(self, seconds=0.3):
        end = time.time() + seconds
        while time.time() < end:
            self.root.update()
            time.sleep(0.005)

    def size(self, w, h):
        w, h = round(w * self.app.scale), round(h * self.app.scale)
        self.root.geometry('%dx%d+0+0' % (w, h))
        self.settle(0.6)
        assert (self.root.winfo_width(), self.root.winfo_height()) == (w, h), 'the window did not take its size'

    def click(self, widget, x, y, state=0, quick=False):
        """A click; quick: soon enough after the last one to make Tk call it a double click."""
        self.clock += 100 if quick else 2000
        widget.event_generate('<ButtonPress-1>', x=int(x), y=int(y), state=state, time=self.clock)
        widget.event_generate('<ButtonRelease-1>', x=int(x), y=int(y), state=state | 0x100, time=self.clock + 30)
        self.settle(0.1)

    def control(self, name):
        x0, y0, x1, y1 = next(c[:4] for c in self.app.map.controls if c[4] == name)
        return (x0 + x1) / 2, (y0 + y1) / 2

    def close(self):
        self.app.fleet.links.clear()
        self.app.launches.clear()
        self.app.on_close()

    def problems(self):
        """What is cut off, squeezed, out of view or on top of something else, as it is laid out now."""
        app, s, out = self.app, self.app.scale, []

        def inside(w, box, name):
            x, y = w.winfo_rootx() - box.winfo_rootx(), w.winfo_rooty() - box.winfo_rooty()
            if (not w.winfo_viewable() or x < -1 or y < -1 or x + w.winfo_width() > box.winfo_width() + 1
                    or y + w.winfo_height() > box.winfo_height() + 1):
                out.append('%s is cut off or out of view' % name)

        def flows(w):
            return ([w] if isinstance(w, g.ui.Flow) else []) + [f for c in w.winfo_children() for f in flows(c)]
        for f in (f for f in flows(self.root) if f.winfo_viewable()):
            for w in (it['w'] for it in f.items if it['shown']):
                inside(w, f, 'a %s in a row' % w.winfo_class())
                if w.winfo_width() < w.winfo_reqwidth() - 1:
                    out.append('a %s is squeezed' % w.winfo_class())
            inside(f, self.root, 'a row')
        for w in (app.start_btn, app.stop_btn, app.select_all_btn) + ((app.fix_btn, app.dismiss_btn) if app.silent else ()):
            inside(w, self.root, w.cget('text'))
        for w in app.order_widgets:
            inside(w, app.col_a, 'a command')
        for sec in app.sections:
            inside(sec.head, app.col_b, 'the heading of ' + sec.button.cget('text'))
        if sum(sec.winfo_reqheight() for sec in app.sections) > app.col_b.winfo_height() + 1:
            out.append('the sections do not fit')
        c = app.roster.canvas
        if c.winfo_height() < app.roster.metrics()[1]:
            out.append('no room for one vehicle')
        texts = [(c.itemcget(i, 'text'), c.bbox(i)) for i in c.find_all() if c.type(i) == 'text']
        out += ['%r runs out of its strip' % t for t, b in texts if b[0] < 0 or b[2] > c.winfo_width()]
        out += ['%r is on top of %r' % (t, u) for (t, a), (u, b) in itertools.combinations(texts, 2)
                if min(a[2], b[2]) - max(a[0], b[0]) > 2 and min(a[3], b[3]) - max(a[1], b[1]) > 6 * s]
        c, controls = app.map.canvas, app.map.controls
        out += ['%s is off the map' % k[4] for k in controls
                if k[0] < 0 or k[1] < 0 or k[2] > c.winfo_width() or k[3] > c.winfo_height()]
        out += ['%s is on top of %s on the map' % (a[4], b[4]) for a, b in itertools.combinations(controls, 2)
                if a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]]
        return out


class Layout(unittest.TestCase):
    def check(self, scale):
        win = Window(scale)
        self.addCleanup(win.close)
        app = win.app
        app.v_wspd.set('5')
        app.apply_wind()                       # the wind shows on the map
        win.launch(range(21, 26))
        for w, h in SIZES:
            win.size(w, h)
            for options, mode, chosen in itertools.product((False, True), ('Digital 720p', 'Analog 480p'), (False, True)):
                if app.options_open != options:
                    app.toggle_options()
                app.v_cam_mode.set(mode)
                app.on_camera_mode()
                app.roster.select([v.inst for v in app.roster.rows] if chosen else ())
                win.settle(0.15)
                with self.subTest(size=(w, h), options=options, mode=mode, chosen=chosen):
                    self.assertEqual(win.problems(), [])
            for silent, options in ((1, True), (5, True), (5, False)):      # and with the notice that some send no UDP
                if app.options_open != options:
                    app.toggle_options()
                for n, link in enumerate(app.fleet.links.values()):
                    link.vehicle.udp_boot = 35 if n < silent else 2
                app.watch_udp()
                win.settle(0.15)
                with self.subTest(size=(w, h), options=options, silent=silent):
                    self.assertTrue(app.notice.winfo_viewable())
                    self.assertEqual(win.problems(), [])
            for link in app.fleet.links.values():
                link.vehicle.udp_boot = 2
            app.watch_udp()

    def test_100_percent(self):
        self.check(1.0)

    @unittest.skipIf(sys.platform == 'darwin', 'macOS scales the whole window itself')
    def test_150_percent(self):
        self.check(1.5)


class Use(unittest.TestCase):
    def setUp(self):
        self.win = Window()
        self.addCleanup(self.win.close)
        self.app, self.map, self.roster = self.win.app, self.win.app.map, self.win.app.roster

    def row(self, n):
        _, height, step = self.roster.metrics()
        return 60, n * step + height / 2 - self.roster.top

    def test_selecting(self):
        win, app, r = self.win, self.app, self.roster
        r.select(())
        self.assertTrue(all('disabled' in w.state() for w in app.order_widgets))
        win.click(r.canvas, *self.row(0))
        self.assertEqual((r.selection(), app.sel_label.cget('text')), ([21], 'To #21'))
        self.assertFalse(any('disabled' in w.state() for w in app.order_widgets))
        self.assertEqual(tuple(app.mode_cb['values']), g.PLANE_MENU)
        win.click(r.canvas, *self.row(2), state=g.ADD_KEY)                    # Ctrl
        self.assertEqual(r.selection(), [21, 23])
        self.assertEqual(set(app.mode_cb['values']), set(g.PLANE_MENU) & set(g.COPTER_MENU))
        win.click(r.canvas, *self.row(0))
        win.click(r.canvas, *self.row(2), state=0x1)                    # Shift
        self.assertEqual(r.selection(), [21, 22, 23])
        app.select_all_btn.invoke()
        self.assertEqual(r.selection(), [21, 22, 23, 24, 25])
        (a, ax, ay), (b, bx, by) = self.map.hits[0], self.map.hits[1]
        win.click(self.map.canvas, bx, by)
        self.assertEqual(r.selection(), [b])
        win.click(self.map.canvas, bx, by, state=g.ADD_KEY, quick=True)
        win.click(self.map.canvas, ax, ay, state=g.ADD_KEY)
        self.assertEqual(r.selection(), [a])

    def test_commands_go_to_the_selection(self):
        app, calls = self.app, self.win.calls
        self.roster.select((22,))
        _, set_mode, arm, disarm, _, takeoff, _ = app.order_widgets
        app.v_mode.set('RTL')
        app.v_alt.set('55')
        del calls[:]
        for b in (set_mode, arm, disarm, takeoff):
            b.invoke()
        self.win.settle()
        self.assertEqual(calls, [(22, 'set_mode', 'RTL'), (22, 'command', 400, 1), (22, 'command', 400, 0),
                                 (22, 'takeoff', 55.0)])

    def test_silent_vehicles(self):
        win, app, calls = self.win, self.app, self.win.calls
        links = app.fleet.links
        L = win.launch((21, 22, 23))
        win.launch((24,), udp=False)
        del calls[:]
        win.settle()
        ask = 'request_param', g.UDP_PORT_PARAM
        self.assertEqual(sorted(calls), [(i,) + ask for i in (21, 22, 23)])     # those with UDP that were started here
        for i, protocol in ((21, 2), (22, 35), (23, 5), (24, 35), (25, 35)):
            links[i].vehicle.udp_boot = protocol
        win.settle()
        self.assertEqual((app.silent, app.notice_text.cget('text')), ([22, 23], "#22, #23 aren't sending to ground stations"))
        self.assertIn('#22', app.msgs.get('1.0', 'end'))
        L.killed.add(23)                                                # stopped
        win.settle()
        self.assertEqual(app.notice_text.cget('text'), "#22 isn't sending to ground stations")
        del calls[:]
        app.fix_btn.invoke()
        win.settle()
        self.assertEqual((calls, app.silent, app.notice.winfo_ismapped()), ([(22, 'fix_udp')], [], 0))
        links[22] = FakeLink(22, 1, calls)                              # it is back, and put right
        links[22].vehicle.udp_boot = 2
        win.settle()
        self.assertIn('#22 sends to ground stations over UDP again', app.msgs.get('1.0', 'end'))
        links[21].vehicle.udp_boot = 35
        win.settle()
        self.assertEqual(app.silent, [21])
        app.dismiss_btn.invoke()
        win.settle()
        self.assertEqual((app.silent, app.notice.winfo_ismapped()), ([], 0))

    def test_instances_are_used_again(self):
        win, app = self.win, self.app
        app.fleet.links.clear()
        started, popen, taken = [], g.subprocess.Popen, g.taken_ports

        def start(*fields):
            for var, value in zip((app.v_inst, app.v_tcp, app.v_swarm), fields):
                var.set(value)
            app.start()
            win.settle(0.25)
            return started[-1], app.v_inst.get(), app.v_tcp.get()

        class Proc:
            pid, poll, wait = 0, lambda self: self.code, lambda self: self.code

            def __init__(self, cmd, **_):
                self.code, self.stdout = None, io.BytesIO()
                opts = dict(zip(cmd, cmd[1:]))
                opts.update(c[1:].split(':', 1) for c in cmd if c.startswith('-') and ':' in c)
                started.append((int(opts.get('Instance') or opts.get('--instance')), opts.get('TcpPort') or opts.get('--tcpport')))
        g.subprocess.Popen, g.taken_ports = Proc, lambda *a: []
        g_kill, g.kill_tree = g.kill_tree, lambda proc: None
        try:
            self.assertEqual(start(), ((0, None), '1', 'auto'))
            self.assertEqual(start(), ((1, None), '2', 'auto'))
            app.launches[0].killed.add(0)                               # Stop vehicle, on the first
            app.launches[0].proc.code = 0
            win.settle(0.25)
            self.assertEqual(app.v_inst.get(), '0')
            app.v_swarm.set('2')                                        # two together: there is room after the other
            win.settle(0.25)
            self.assertEqual(app.v_inst.get(), '2')
            self.assertEqual(start(*(app.v_inst.get(), '6000', '2')), ((2, '6000'), '4', '6020'))
            app.v_swarm.set('1')
            win.settle(0.25)
            self.assertEqual((app.v_inst.get(), app.v_tcp.get()), ('0', '6020'))
            app.v_inst.set('7')                                         # the user's own choice stays
            win.settle(0.25)
            self.assertEqual(app.v_inst.get(), '7')
            self.assertEqual(start(), ((7, '6020'), '8', '6030'))
            for L in app.launches:
                L.proc.code = 0
            win.settle(0.25)
            self.assertEqual((app.v_inst.get(), app.v_tcp.get()), ('7', '6000'))
        finally:
            g.subprocess.Popen, g.taken_ports, g.kill_tree = popen, taken, g_kill

    def test_map(self):
        win, m, c = self.win, self.map, self.map.canvas
        zoom = m.zoom
        win.click(c, *win.control('in'))
        self.assertEqual(m.zoom, zoom + 1)
        win.click(c, *win.control('out'))
        win.click(c, *win.control('out'), quick=True)                   # not swallowed as a double click
        self.assertEqual(m.zoom, zoom - 1)
        win.click(c, *win.control('fit'))
        self.assertTrue(m.in_view([(v.lat, v.lon) for v in self.roster.rows]))
        win.click(c, *win.control('map Streets'))
        self.assertEqual(m.tiles.style, 'Streets')
        self.app.fleet.links.clear()                                    # with nothing running, Home moves the map
        win.settle(0.5)
        self.app.v_home.set('CMAC')
        self.app.on_home()
        lat, lon = g.from_world(m.cx, m.cy, m.zoom, m.T)
        self.assertLess(abs(lat + 35.363261) + abs(lon - 149.165230), 0.001)

    def test_panel(self):
        win, app = self.win, self.app
        for size, beside, two in (((1440, 880), True, False), ((720, 1000), False, True), ((1900, 620), True, True)):
            win.size(*size)
            self.assertEqual((app.split.beside, app.two_cols), (beside, two), size)
        win.size(1440, 880)
        self.assertTrue(all(sec.opened for sec in app.sections))
        win.size(1000, 640)
        self.assertFalse(all(sec.opened for sec in app.sections))       # folded for want of room ...
        win.size(1440, 880)
        self.assertTrue(all(sec.opened for sec in app.sections))        # ... and open again
        app.wind_sec.toggle()
        win.size(1000, 640)
        win.size(1440, 880)
        self.assertFalse(app.wind_sec.opened)                           # but not one folded by hand

    def test_log_follows(self):
        win, app = self.win, self.app
        for i in range(80):
            app.msg('#21 a message long enough to wrap in a narrow panel, number %d of them all' % i)
        win.size(1000, 640)
        win.size(1440, 880)
        app.msg('#21 newest')
        win.settle()
        self.assertGreater(app.msgs.yview()[1], 0.999)

    def test_repaint_is_quick(self):
        start = time.time()                    # small pictures tiled over large widgets once made this take seconds
        self.root = self.win.root
        for _ in range(3):
            if sys.platform == 'win32':
                top = ctypes.c_void_p(ctypes.windll.user32.GetParent(self.root.winfo_id()))
                ctypes.windll.user32.RedrawWindow(top, None, None, 0x1 | 0x80 | 0x4)
            self.root.update()
        self.assertLess((time.time() - start) / 3, 1.0)

    def test_dark_colours_are_neutral(self):
        for name in ('INK', 'PANEL', 'WELL', 'FIELD', 'HOVER', 'LINE', 'EDGE', 'SELECT_BG'):
            c = getattr(g.ui, name)
            self.assertTrue(c[1:3] == c[3:5] == c[5:7], (name, c))


class Net(unittest.TestCase):
    def test_a_family_that_does_not_answer_goes_last(self):
        listener = socket.create_server(('127.0.0.1', 0))
        self.addCleanup(listener.close)
        port, real = listener.getsockname()[1], socket.getaddrinfo
        tried = []

        class Socket(socket.socket):
            def connect(self, addr):
                tried.append(self.family)
                if self.family == socket.AF_INET6:
                    raise socket.timeout('no answer')
                super().connect(addr)
        plain, socket.socket = socket.socket, Socket
        socket.getaddrinfo = lambda *a, **k: [(socket.AF_INET6, socket.SOCK_STREAM, 6, '', ('::1', port, 0, 0)),
                                              (socket.AF_INET, socket.SOCK_STREAM, 6, '', ('127.0.0.1', port))]
        try:
            sitl_net._failed.clear()
            for _ in range(2):
                sitl_net.connect(('tiles.example', port), 5).close()
        finally:
            socket.socket, socket.getaddrinfo = plain, real
        self.assertEqual(tried, [socket.AF_INET6, socket.AF_INET, socket.AF_INET])


if __name__ == '__main__':
    unittest.main()
