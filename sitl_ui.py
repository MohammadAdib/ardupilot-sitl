"""The look and the layout pieces of sitl_gui.py.

A dark instrument-panel theme for Tk, drawn here at whatever scale the display has (no image files: the rounded
buttons, fields, switches and arrows are painted pixel by pixel and handed to Tk as PNGs), and the pieces of
layout Tk doesn't have: rows that wrap, sections that fold, a choice shown as segments, tooltips, and a split
that puts its second pane beside the first or under it, whichever the window's shape suits.

Standard library only, like sitl_gui.py.
"""

import base64
import math
import struct
import sys
import zlib

import tkinter as tk
from tkinter import font as tkfont, ttk

# Greys without a tint, round the grey of Windows' dark title bar (#202020), so that the bar and what is under it
# look like one piece. Everything that holds controls has that colour; wells (lists, logs, text fields) are sunk
# into it, buttons stand up from it, and what is selected or switched on is light. Colour is left to what means
# something, as on an annunciator panel: green starts, red stops, amber is live (armed) or needs a look, and
# each vehicle has its own.
INK, PANEL, WELL, FIELD, HOVER, LINE, EDGE = '#131313', '#202020', '#171717', '#2d2d2d', '#383838', '#3c3c3c', '#5c5c5c'
TEXT, DIM, FAINT = '#f0f0f0', '#a8a8a8', '#7c7c7c'
GO, GO_HI, GO_LO = '#35c477', '#4bd88a', '#2aa863'
STOP, STOP_HI, STOP_LO = '#e5484d', '#f2666a', '#c93b40'
CAUTION, SELECT, SELECT_BG = '#f5a524', '#dcdcdc', '#3a3a3a'
ERR, WARN = '#ff7b7b', '#f5b942'


def rgb(colour):
    return tuple(int(colour[i:i + 2], 16) / 255.0 for i in (1, 3, 5))


def mix(a, b, t):
    """The colour t of the way from a to b."""
    return '#%02x%02x%02x' % tuple(round(255 * (x + (y - x) * t)) for x, y in zip(rgb(a), rgb(b)))


# --------------------------------------------------------------------------------------------- painting

def png(w, h, rgba):
    """A PNG file's bytes: w x h pixels of RGBA."""
    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xFFFFFFFF)
    rows = b''.join(b'\x00' + bytes(rgba[y * w * 4:(y + 1) * w * 4]) for y in range(h))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 6, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(rows, 6)) + chunk(b'IEND', b''))


def box(x0, y0, x1, y1, radius=0.0):
    """A rectangle with rounded corners, as a function giving how much of the pixel at (x, y) it covers."""
    cx, cy, hw, hh = (x0 + x1) / 2.0, (y0 + y1) / 2.0, (x1 - x0) / 2.0, (y1 - y0) / 2.0
    r = max(0.0, min(radius, hw, hh))

    def cover(x, y):
        qx, qy = abs(x - cx) - (hw - r), abs(y - cy) - (hh - r)
        d = math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0) - r
        return min(1.0, max(0.0, 0.5 - d))
    return cover


def stroke(points, width):
    """A line through points, with round ends and joints."""
    segs = list(zip(points, points[1:]))

    def cover(x, y):
        d = 1e9
        for (ax, ay), (bx, by) in segs:
            vx, vy = bx - ax, by - ay
            t = ((x - ax) * vx + (y - ay) * vy) / ((vx * vx + vy * vy) or 1.0)
            t = min(1.0, max(0.0, t))
            d = min(d, math.hypot(x - ax - vx * t, y - ay - vy * t))
        return min(1.0, max(0.0, 0.5 + width / 2.0 - d))
    return cover


def paint(w, h, layers):
    """RGBA bytes of w x h pixels: layers of (colour, opacity, shape), each painted over the ones before."""
    out = bytearray(w * h * 4)
    layers = [(rgb(c), o, f) for c, o, f in layers]
    at = 0
    for y in range(h):
        for x in range(w):
            r = g = b = a = 0.0
            for (cr, cg, cb), opacity, shape in layers:
                c = shape(x + 0.5, y + 0.5) * opacity
                if c > 0.0:
                    r, g, b, a = cr * c + r * (1 - c), cg * c + g * (1 - c), cb * c + b * (1 - c), c + a * (1 - c)
            if a > 0.0:
                out[at:at + 4] = (round(255 * r / a), round(255 * g / a), round(255 * b / a), round(255 * a))
            at += 4
    return out


def stretch(src, sw, sh, w, h, edge):
    """A small picture of a panel made w x h: its corners (edge pixels each way) kept, its middle repeated."""
    edge = min(edge, w // 2, h // 2, (sw - 1) // 2, (sh - 1) // 2)
    mid = sw // 2

    def row(y):
        line = src[y * sw * 4:(y + 1) * sw * 4]
        return line[:edge * 4] + line[mid * 4:mid * 4 + 4] * (w - 2 * edge) + line[(sw - edge) * 4:]
    top = b''.join(bytes(row(y)) for y in range(edge))
    middle = bytes(row(sh // 2)) * (h - 2 * edge)
    bottom = b''.join(bytes(row(y)) for y in range(sh - edge, sh))
    return top + middle + bottom


# --------------------------------------------------------------------------------------------- theme

class Theme:
    """Fonts, pictures and ttk styles, made for one display scale (1.0 = 96 dpi)."""

    def __init__(self, root, scale):
        self.root, self.s = root, scale
        self.images = {}
        self._sources = {}
        self.fonts()
        self.styles()

    def px(self, v):
        return max(1, int(round(v * self.s)))

    # fonts
    def fonts(self):
        """Bahnschrift, Windows' DIN: the lettering of instrument placards, with narrow cuts whose figures stay
        in their columns. Elsewhere, the nearest thing installed, else Tk's own font."""
        have = set(tkfont.families(self.root))
        base = tkfont.nametofont('TkDefaultFont')
        size = base.actual('size')
        size = size if size > 0 else 9
        family = next((f for f in ('Bahnschrift', 'DIN 2014', 'Barlow', 'IBM Plex Sans', 'Inter')
                       if f in have), None)
        narrow = next((f for f in ('Bahnschrift SemiCondensed', 'Barlow Semi Condensed',
                                   'IBM Plex Sans Condensed', 'Roboto Condensed', 'DejaVu Sans Condensed')
                       if f in have), family)
        semi = 'Bahnschrift SemiBold' if 'Bahnschrift SemiBold' in have else None
        up = 1 if family == 'Bahnschrift' else 0        # it runs small beside Segoe UI

        def make(fam, pt, bold=False):
            f = tkfont.Font(self.root, font=base)
            if fam:
                f.configure(family=fam)
            f.configure(size=pt, weight='bold' if bold else 'normal')
            return f
        if family or sys.platform != 'darwin':           # (X11's text fields have a larger font than the rest)
            for name in ('TkDefaultFont', 'TkTextFont', 'TkMenuFont', 'TkHeadingFont', 'TkTooltipFont'):
                try:
                    tkfont.nametofont(name).configure(family=family or base.actual('family'), size=size + up)
                except tk.TclError:
                    pass
        self.font = tkfont.nametofont('TkDefaultFont')
        self.small = make(family, size + up - 1)
        self.strong = make(semi or family, size + up, bold=not semi)
        self.title = make(semi or family, size + up + 1, bold=not semi)
        self.figure = make(narrow, size + up)                      # telemetry: figures that hold their columns
        self.figure_small = make(narrow, size + up - 1)
        self.big = make(semi or family, size + up + 4, bold=not semi)      # a vehicle's instance number
        fixed = next((f for f in ('Cascadia Mono', 'Consolas', 'DejaVu Sans Mono', 'Menlo') if f in have), None)
        self.mono = make(fixed, size) if fixed else tkfont.nametofont('TkFixedFont')

    # pictures
    def image(self, key, w, h, layers):
        """A Tk image painted once and kept under key."""
        if key not in self.images:
            self.images[key] = tk.PhotoImage(master=self.root, data=base64.b64encode(png(w, h, paint(w, h, layers))))
        return self.images[key]

    def _plate(self, fill, border, radius, opacity):
        """The pixels of a small rounded plate: fill (None: hollow) with a border (None: none)."""
        r, bw = self.px(radius), self.px(1) if border else 0
        n = 2 * r + 3
        outer, inner = box(0, 0, n, n, r), box(bw, bw, n - bw, n - bw, max(0, r - bw))
        layers = []
        if border:        # hollow: only the ring between the two outlines
            layers.append((border, 1.0, outer if fill else lambda x, y: max(0.0, outer(x, y) - inner(x, y))))
        if fill:
            layers.append((fill, opacity, inner if border else outer))
        return paint(n, n, layers), n, r

    def plate(self, fill, border=None, radius=6, opacity=1.0, middle=160):
        """A rounded plate for ttk to stretch: its corners stay, its middle repeats. The middle is large because
        ttk fills a widget by drawing it over and over, and each drawing is slow: with one of a few pixels, a
        window full of these takes seconds to repaint."""
        return self.panel(2 * self.px(radius) + self.px(middle), 2 * self.px(radius) + self.px(middle), fill, border,
                          radius, opacity)

    def least(self, radius=6):
        """The size a plate may shrink to (ttk otherwise takes the picture's own size for it)."""
        return {'width': 2 * self.px(radius) + 3, 'height': 2 * self.px(radius) + 3}

    def panel(self, w, h, fill, border=None, radius=6, opacity=1.0):
        """A rounded plate of any size (for a canvas): the small one's corners with its middle repeated."""
        w, h = max(2, int(w)), max(2, int(h))
        key = ('panel', w, h, fill, border, radius, opacity)
        if key not in self.images:
            skey = (fill, border, radius, opacity)
            if skey not in self._sources:
                self._sources[skey] = self._plate(fill, border, radius, opacity)
            src, n, r = self._sources[skey]
            self.images[key] = tk.PhotoImage(master=self.root, data=base64.b64encode(
                png(w, h, stretch(src, n, n, w, h, r + 1))))
        return self.images[key]

    def chevron(self, colour, way='down', size=10, weight=1.6, left=0, right=0):
        """An arrowhead, with room to its left and right as part of the picture (ttk gives a picture none)."""
        n, x0 = self.px(size), self.px(left) if left else 0
        w = x0 + n + (self.px(right) if right else 0)
        a, b, m = n * 0.24, n * 0.76, n * 0.5
        pts = {'down': ((a, n * 0.36), (m, n * 0.66), (b, n * 0.36)), 'up': ((a, n * 0.64), (m, n * 0.34), (b, n * 0.64)),
               'right': ((n * 0.36, a), (n * 0.66, m), (n * 0.36, b))}[way]
        return self.image(('chevron', colour, way, size, weight, left, right), w, n,
                          [(colour, 1.0, stroke([(x + x0, y) for x, y in pts], self.s * weight))])

    def switch(self, track, knob, on):
        """A switch, with the room between it and its label as part of the picture."""
        w, h = self.px(30), self.px(16)
        m = self.px(2.5)
        k = h - 2 * m
        x = w - m - k if on else m
        return self.image(('switch', track, knob, on), w + self.px(8), h, [(track, 1.0, box(0, 0, w, h, h)),
                                                                           (knob, 1.0, box(x, m, x + k, m + k, k))])

    # styles
    def styles(self):
        s, px, root = self.s, self.px, self.root
        st = self.style = ttk.Style(root)
        if 'sitl' not in st.theme_names():
            st.theme_create('sitl', parent='clam')
        st.theme_use('sitl')
        st.configure('.', background=PANEL, foreground=TEXT, fieldbackground=WELL, bordercolor=LINE, lightcolor=LINE,
                     darkcolor=LINE, troughcolor=WELL, selectbackground=SELECT_BG, selectforeground=TEXT,
                     insertcolor=TEXT, arrowcolor=DIM, focuscolor=PANEL, font=self.font)
        st.map('.', foreground=[('disabled', FAINT)])
        root.configure(background=INK)
        for name, colour, font in (('TLabel', TEXT, self.font), ('Dim.TLabel', DIM, self.font),
                                   ('Faint.TLabel', FAINT, self.small), ('Small.TLabel', DIM, self.small),
                                   ('Title.TLabel', TEXT, self.title), ('Strong.TLabel', TEXT, self.strong),
                                   ('Warn.TLabel', WARN, self.strong)):
            st.configure(name, foreground=colour, background=PANEL, font=font)
        st.configure('TFrame', background=PANEL)
        st.configure('Ink.TFrame', background=INK)
        st.configure('WellBg.TFrame', background=WELL)

        def element(name, images, border=None, **kw):
            """images: the default one, then (state, ..., image) in the order they are tried."""
            if name not in st.element_names():
                if border is not None:
                    kw['border'] = border
                kw.setdefault('padding', 0)
                st.element_create(name, 'image', images[0], *images[1:], **kw)

        # buttons: raised plates
        def button(style, name, plates, fg, pad=(12, 5), font=None, anchor='center'):  # pad: logical px
            element(name, plates, border=px(6), sticky='nsew', **self.least())
            st.layout(style, [(name, {'sticky': 'nswe', 'children': [
                ('Button.padding', {'sticky': 'nswe', 'children': [('Button.label', {'sticky': 'nswe'})]})]})])
            st.configure(style, padding=(px(pad[0]), px(pad[1])), anchor=anchor, background=PANEL,
                         font=font or self.font, foreground=fg[0])
            st.map(style, foreground=fg[1])

        def states(normal, **others):
            """Plates for a button's states, in the order ttk should try them."""
            order = ('disabled', 'pressed', 'active', 'focus')
            return [self.plate(*normal)] + [(k, self.plate(*others[k])) for k in order if k in others]
        off = (PANEL, mix(PANEL, LINE, 0.6))
        button('TButton', 'Plate.button', states((FIELD, LINE), disabled=off, pressed=(LINE, EDGE),
                                                 active=(HOVER, EDGE), focus=(FIELD, EDGE)),
               (TEXT, [('disabled', FAINT)]))
        button('Go.TButton', 'Go.button', states((GO, GO), disabled=off, pressed=(GO_LO, GO_LO), active=(GO_HI, GO_HI),
                                                 focus=(GO, mix(GO, '#ffffff', 0.55))),
               ('#04170c', [('disabled', FAINT)]), font=self.strong)
        dim_red = mix(PANEL, STOP, 0.55)
        button('Stop.TButton', 'Stop.button', states((mix(PANEL, STOP, 0.10), dim_red), disabled=off,
                                                     pressed=(STOP_LO, STOP_LO), active=(STOP, STOP),
                                                     focus=(mix(PANEL, STOP, 0.10), STOP_HI)),
               (STOP_HI, [('disabled', FAINT), ('pressed', '#ffffff'), ('active', '#ffffff')]))
        button('Ghost.TButton', 'Ghost.button', states((None, None), pressed=(LINE, None), active=(HOVER, None),
                                                       focus=(None, EDGE)),
               (DIM, [('disabled', FAINT), ('active', TEXT)]), pad=(8, 5))
        button('Section.TButton', 'Fold.button', states((None, None), pressed=(LINE, None), active=(HOVER, None),
                                                        focus=(None, EDGE)),
               (TEXT, []), pad=(6, 4), font=self.title, anchor='w')

        # wells: places to type or choose
        well = states((WELL, LINE), disabled=(PANEL, mix(PANEL, LINE, 0.6)), focus=(WELL, SELECT), active=(WELL, EDGE))
        element('Well.field', well, border=px(6), sticky='nsew', **self.least())

        def arrow(way, size, left, right):
            """The pictures of a field's arrow, by state, held off its right edge."""
            return [self.chevron(DIM, way, size, 1.6, left, right)] + [
                (state, self.chevron(colour, way, size, 1.6, left, right))
                for state, colour in (('disabled', FAINT), ('pressed', SELECT), ('active', TEXT))]
        element('Combo.downarrow', arrow('down', 10, 2, 7), sticky='')
        element('Spin.uparrow', arrow('up', 8, 2, 7), sticky='')
        element('Spin.downarrow', arrow('down', 8, 2, 7), sticky='')
        pad = (px(8), px(5), px(4), px(5))
        st.layout('TEntry', [('Well.field', {'sticky': 'nswe', 'children': [
            ('Entry.padding', {'sticky': 'nswe', 'children': [('Entry.textarea', {'sticky': 'nswe'})]})]})])
        st.layout('TCombobox', [('Well.field', {'sticky': 'nswe', 'children': [
            ('Combo.downarrow', {'side': 'right', 'sticky': ''}),
            ('Combobox.padding', {'expand': '1', 'sticky': 'nswe', 'children': [
                ('Combobox.textarea', {'sticky': 'nswe'})]})]})])
        st.layout('TSpinbox', [('Well.field', {'side': 'top', 'sticky': 'we', 'children': [
            ('null', {'side': 'right', 'sticky': '', 'children': [
                ('Spin.uparrow', {'side': 'top', 'sticky': 'e'}), ('Spin.downarrow', {'side': 'bottom', 'sticky': 'e'})]}),
            ('Spinbox.padding', {'sticky': 'nswe', 'children': [('Spinbox.textarea', {'sticky': 'nswe'})]})]})])
        for w in ('TEntry', 'TCombobox', 'TSpinbox'):
            st.configure(w, padding=pad, foreground=TEXT, background=PANEL, fieldbackground=WELL, insertcolor=TEXT,
                         selectbackground=mix(WELL, SELECT, 0.35), selectforeground='#ffffff')
            st.map(w, foreground=[('disabled', FAINT)], selectbackground=[('readonly', WELL), ('!focus', WELL)],
                   selectforeground=[('readonly', TEXT), ('!focus', TEXT)])
        for opt, val in (('background', FIELD), ('foreground', TEXT), ('selectBackground', SELECT_BG),
                         ('selectForeground', '#ffffff'), ('borderWidth', 0), ('font', self.font)):
            root.option_add('*TCombobox*Listbox.' + opt, val)

        # a switch, for yes or no
        on, offk = self.switch(SELECT, PANEL, True), self.switch(LINE, DIM, False)
        element('Switch.indicator', [offk, ('disabled', 'selected', self.switch(mix(PANEL, SELECT, 0.3), PANEL, True)),
                                     ('disabled', self.switch(mix(PANEL, LINE, 0.6), FAINT, False)), ('selected', on),
                                     ('active', self.switch(EDGE, TEXT, False))],
                sticky='')
        st.layout('TCheckbutton', [('Checkbutton.padding', {'sticky': 'nswe', 'children': [
            ('Switch.indicator', {'side': 'left', 'sticky': ''}),
            ('Checkbutton.label', {'side': 'left', 'sticky': 'nswe'})]})])
        st.configure('TCheckbutton', background=PANEL, foreground=TEXT, padding=(0, px(3)))
        st.map('TCheckbutton', background=[('active', PANEL)], foreground=[('disabled', FAINT)])

        # one choice of a few, as segments in a well
        element('Seg.plate', states((None, None), disabled=(None, None), pressed=(LINE, EDGE),
                                    active=(mix(WELL, FIELD, 0.6), None)), border=px(6), sticky='nsew',
                **self.least())
        element('Seg.chosen', [self.plate(FIELD, EDGE)], border=px(6), sticky='nsew', **self.least())
        st.layout('Seg.TRadiobutton', [('Seg.plate', {'sticky': 'nswe', 'children': [
            ('Radiobutton.padding', {'sticky': 'nswe', 'children': [('Radiobutton.label', {'sticky': 'nswe'})]})]})])
        st.layout('On.Seg.TRadiobutton', [('Seg.chosen', {'sticky': 'nswe', 'children': [
            ('Radiobutton.padding', {'sticky': 'nswe', 'children': [('Radiobutton.label', {'sticky': 'nswe'})]})]})])
        for name, fg in (('Seg.TRadiobutton', DIM), ('On.Seg.TRadiobutton', TEXT)):
            st.configure(name, padding=(px(11), px(4)), anchor='center', background=WELL, foreground=fg, font=self.font)
            st.map(name, foreground=[('disabled', FAINT), ('active', TEXT)], background=[('active', WELL)])
        element('Well.frame', [self.plate(WELL, LINE, 8, middle=400)], border=px(8), sticky='nsew', **self.least(8))
        st.layout('Well.TFrame', [('Well.frame', {'sticky': 'nswe'})])
        st.configure('Well.TFrame', background=PANEL)

        # a slider
        th, k = px(4), px(16)       # the trough's picture is as tall as the knob, with its line down the middle
        tw, t0 = 2 * th + px(120), (px(16) - px(4)) // 2
        trough = self.image(('trough',), tw, k, [(EDGE, 1.0, box(0, t0, tw, t0 + th, th))])
        trough_off = self.image(('trough', 'off'), tw, k, [(mix(PANEL, LINE, 0.6), 1.0, box(0, t0, tw, t0 + th, th))])

        def knob(key, fill, ring):
            return self.image(('knob', key), k, k, [(ring, 1.0, box(0, 0, k, k, k)),
                                                    (fill, 1.0, box(s * 2, s * 2, k - s * 2, k - s * 2, k))])
        element('Thin.trough', [trough, ('disabled', trough_off)], border=(th, 0), sticky='ew',
                width=2 * th + 1)
        element('Thin.slider', [knob('n', '#ffffff', SELECT), ('disabled', knob('d', FAINT, mix(PANEL, LINE, 0.6))),
                                ('pressed', knob('p', SELECT, SELECT)),
                                ('active', knob('h', '#ffffff', mix(SELECT, '#ffffff', 0.4)))],
                sticky='')
        st.layout('Horizontal.TScale', [('Thin.trough', {'sticky': 'ew', 'children': [
            ('Thin.slider', {'side': 'left', 'sticky': ''})]})])
        st.configure('Horizontal.TScale', background=PANEL)

        # a slim scroll bar, beside a well
        bw = px(8)
        long = 2 * bw + px(120)
        thumb = self.image(('thumb',), bw, long, [(LINE, 1.0, box(s, 0, bw - s, long, bw))])
        thumb_hi = self.image(('thumb', 'hi'), bw, long, [(EDGE, 1.0, box(s, 0, bw - s, long, bw))])
        blank = self.image(('blank',), bw, long, [(WELL, 1.0, box(0, 0, bw, long, 0))])
        element('Slim.trough', [blank], sticky='ns', height=3)
        element('Slim.thumb', [thumb, ('pressed', thumb_hi), ('active', thumb_hi)], border=(0, bw), sticky='ns',
                height=2 * bw + 1)
        st.layout('Vertical.TScrollbar', [('Slim.trough', {'sticky': 'ns', 'children': [
            ('Slim.thumb', {'expand': '1', 'sticky': 'nswe'})]})])
        st.configure('Vertical.TScrollbar', background=WELL, troughcolor=WELL, borderwidth=0, arrowsize=bw)


def menu(root, theme):
    """A right-click menu in the theme's colours."""
    return tk.Menu(root, tearoff=0, background=FIELD, foreground=TEXT, activebackground=SELECT_BG,
                   activeforeground='#ffffff', borderwidth=1, font=theme.font)


# --------------------------------------------------------------------------------------------- layout pieces

class Flow(ttk.Frame):
    """Lays its items out left to right and starts a new row when one is full, so nothing is ever cut off.
    An item can take the room left in its row (grow, up to most pixels), sit at the right end of the first row
    (right), or start a new row (br)."""

    def __init__(self, parent, gap=8, rowgap=6, **kw):
        super().__init__(parent, **kw)
        self.gap, self.rowgap = gap, rowgap
        self.items = []
        self._last = self._height = None
        self.bind('<Configure>', lambda e: self.arrange(e.width))

    def add(self, widget, grow=0, right=False, br=False, shown=True, most=None):
        self.items.append({'w': widget, 'grow': grow, 'right': right, 'br': br, 'shown': shown, 'most': most})
        self.after_idle(self.arrange)
        return widget

    def show(self, widget, shown=True):
        for it in self.items:
            if it['w'] is widget and it['shown'] != shown:
                it['shown'] = shown
                if not shown:
                    widget.place_forget()
                self._last = None
                self.arrange()

    def arrange(self, width=None):
        width = width or self.winfo_width()
        if width <= 1:
            return
        shown = [it for it in self.items if it['shown']]
        sizes = {id(it): (it['w'].winfo_reqwidth(), it['w'].winfo_reqheight()) for it in shown}
        state = (width, tuple(sorted(sizes.items())), tuple(id(it) for it in shown))
        if state == self._last:
            return
        self._last = state
        right = [it for it in shown if it['right']]
        left = [it for it in shown if not it['right']]
        held = sum(sizes[id(it)][0] + self.gap for it in right)
        # The right-hand items share the first row, unless the first item then has no room: then a last row is theirs.
        own = bool(right and left and sizes[id(left[0])][0] > width - held)
        rows, row, used = [], [], 0
        for it in left:
            w = sizes[id(it)][0]
            room = width - (held if not rows and not own else 0)
            if row and (it['br'] or used + w > room):
                rows.append(row)
                row, used = [], 0
            row.append(it)
            used += w + self.gap
        if row or not rows:
            rows.append(row)
        if own:
            rows.append([])
        theirs = len(rows) - 1 if own else 0
        y = 0
        for n, row in enumerate(rows):
            room = width - (held if n == theirs and not own else 0)
            height = max([sizes[id(it)][1] for it in row + (right if n == theirs else [])] + [1])
            spare = room - sum(sizes[id(it)][0] for it in row) - self.gap * max(0, len(row) - 1)
            grow = sum(it['grow'] for it in row)
            x = 0
            for it in row:
                w, h = sizes[id(it)]
                if grow and it['grow'] and spare > 0:
                    w += int(spare * it['grow'] / grow)
                    if it['most']:
                        w = max(sizes[id(it)][0], min(w, it['most']))
                w = min(w, room - x) if room - x > 20 else w
                it['w'].place(x=x, y=y + (height - h) // 2, width=w, height=h)
                x += w + self.gap
            if n == theirs:
                x = width
                for it in reversed(right):
                    w, h = sizes[id(it)]
                    x -= w
                    it['w'].place(x=x, y=y + (height - h) // 2, width=w, height=h)
                    x -= self.gap
            y += height + self.rowgap
        total = max(1, y - self.rowgap)
        if total != self._height:
            self._height = total
            self.configure(height=total)


class Segmented(ttk.Frame):
    """One choice of a few, all of them in view: segments in a well. var holds the chosen value."""

    def __init__(self, parent, var, choices, command=None, scale=1.0):
        """choices: (value, text) pairs."""
        super().__init__(parent, style='Well.TFrame', padding=max(2, int(round(2 * scale))))
        self.var, self.command, self.buttons = var, command, {}
        for value, text in choices:
            b = ttk.Radiobutton(self, text=text, value=value, variable=var, style='Seg.TRadiobutton',
                                command=self._chosen, takefocus=True)
            b.pack(side='left', fill='both', expand=True)
            self.buttons[value] = b
        self._trace = var.trace_add('write', lambda *a: self._paint())
        self._paint()

    def _paint(self):
        for value, b in self.buttons.items():
            try:
                b.configure(style='On.Seg.TRadiobutton' if str(self.var.get()) == str(value) else 'Seg.TRadiobutton')
            except tk.TclError:
                pass

    def _chosen(self):
        self._paint()
        if self.command:
            self.command()

    def state(self, spec):
        for b in self.buttons.values():
            b.state(spec)


class Section(ttk.Frame):
    """A titled part of the panel that folds down to its heading: the heading then says, in a few words, what
    is inside (summary)."""

    def __init__(self, parent, theme, title, opened=True, on_toggle=None):
        super().__init__(parent)
        self.theme, self.on_toggle, self.opened = theme, on_toggle, opened
        self.auto = False        # folded to make room, not by the user: opened again when there is room
        self.touched = 0
        self.rule = tk.Frame(self, background=LINE, height=1)
        self.rule.pack(fill='x')
        px = theme.px
        self.head = ttk.Frame(self, padding=(px(6), px(3), px(10), px(3)))
        self.head.pack(fill='x')
        self.button = ttk.Button(self.head, text=title, style='Section.TButton', compound='left', command=self.toggle,
                                 image=self._arrow())
        self.button.pack(side='left')
        self.tools = ttk.Frame(self.head)
        self.tools.pack(side='right')
        self.summary = ttk.Label(self.head, style='Dim.TLabel', anchor='w')
        self.summary.pack(side='left', fill='x', expand=True, padx=(px(6), px(6)))
        self.summary.bind('<Button-1>', lambda e: self.toggle())
        self.body = ttk.Frame(self, padding=(px(14), px(2), px(14), px(12)))
        if opened:
            self.body.pack(fill='both', expand=True)

    def _arrow(self):
        return self.theme.chevron(DIM, 'down' if self.opened else 'right', 12, 1.7)

    def toggle(self):
        self.set(not self.opened, by_user=True)

    def set(self, opened, by_user=False):
        if opened == self.opened:
            return
        self.opened = opened
        self.auto = not opened and not by_user
        if opened:
            self.body.pack(fill='both', expand=True)
        else:
            self.body.pack_forget()
        self.button.configure(image=self._arrow())
        if self.on_toggle:
            self.on_toggle(self, by_user)

    def say(self, text):
        """The few words beside the heading."""
        if self.summary.cget('text') != text:
            self.summary.configure(text=text)


class Tooltip:
    """A line or two of help that shows when the pointer rests on a widget."""

    def __init__(self, widget, text, theme, wrap=340):
        self.widget, self.text, self.theme, self.wrap = widget, text, theme, wrap
        self.tip = self.job = None
        widget.bind('<Enter>', self._enter, add='+')
        widget.bind('<Leave>', self._leave, add='+')
        widget.bind('<ButtonPress>', self._leave, add='+')

    def _enter(self, _e):
        self._leave()
        self.job = self.widget.after(550, self._show)

    def _leave(self, _e=None):
        if self.job:
            self.widget.after_cancel(self.job)
            self.job = None
        if self.tip:
            self.tip.destroy()
            self.tip = None

    def _show(self):
        self.job = None
        text = self.text() if callable(self.text) else self.text
        if not text or not self.widget.winfo_viewable():
            return
        tip = self.tip = tk.Toplevel(self.widget)
        tip.wm_overrideredirect(True)
        try:
            tip.wm_attributes('-topmost', True)
        except tk.TclError:
            pass
        tip.configure(background=EDGE)
        tk.Label(tip, text=text, justify='left', wraplength=int(self.wrap * self.theme.s), background=FIELD,
                 foreground=TEXT, font=self.theme.small, padx=self.theme.px(8), pady=self.theme.px(5)).pack(padx=1, pady=1)
        tip.update_idletasks()
        w, h = tip.winfo_reqwidth(), tip.winfo_reqheight()
        x = self.widget.winfo_rootx()
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + self.theme.px(6)
        sw, sh = self.widget.winfo_screenwidth(), self.widget.winfo_screenheight()
        if y + h > sh:
            y = self.widget.winfo_rooty() - h - self.theme.px(6)
        tip.wm_geometry('+%d+%d' % (max(0, min(x, sw - w)), max(0, y)))


class Split(tk.Frame):
    """Two panes with a bar to drag between them. The second pane stands beside the first in a wide window and
    lies under it in a tall or narrow one; how much room it has is kept for each arrangement."""

    def __init__(self, parent, scale, plan):
        """plan(width, height) -> (beside, size, least, most): where the second pane goes and its size in pixels
        across (beside) or down (under), with the least and most the bar may be dragged to."""
        super().__init__(parent, background=INK)
        self.s, self.plan = scale, plan
        self.first = self.second = None
        self.beside = True
        self.chosen = {}          # the user's own size, per arrangement
        self.bar = tk.Frame(self, background=INK, cursor='sb_h_double_arrow')
        self.grip = tk.Frame(self.bar, background=LINE)
        self.bar.bind('<B1-Motion>', self._drag)
        self.grip.bind('<B1-Motion>', self._drag)
        self.bar.bind('<Double-Button-1>', self._reset)
        self.grip.bind('<Double-Button-1>', self._reset)
        for w in (self.bar, self.grip):
            w.bind('<Enter>', lambda e: self.grip.configure(background=SELECT))
            w.bind('<Leave>', lambda e: self.grip.configure(background=LINE))
        self.bind('<Configure>', lambda e: self.arrange())
        self.on_arrange = None

    def set(self, first, second):
        self.first, self.second = first, second
        self.arrange()

    def arrange(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w <= 1 or h <= 1 or self.first is None:
            return
        beside, size, least, most = self.plan(w, h)
        size = int(min(most, max(least, self.chosen.get(beside, size))))
        bar = max(4, int(round(6 * self.s)))
        self.beside, self.size, self.limits = beside, size, (least, most)
        if beside:
            self.first.place(x=0, y=0, width=max(1, w - size - bar), height=h)
            self.bar.place(x=w - size - bar, y=0, width=bar, height=h)
            self.second.place(x=w - size, y=0, width=size, height=h)
            self.grip.place(relx=0.5, rely=0.5, anchor='center', width=max(2, bar // 3), height=int(44 * self.s))
        else:
            self.first.place(x=0, y=0, width=w, height=max(1, h - size - bar))
            self.bar.place(x=0, y=h - size - bar, width=w, height=bar)
            self.second.place(x=0, y=h - size, width=w, height=size)
            self.grip.place(relx=0.5, rely=0.5, anchor='center', width=int(44 * self.s), height=max(2, bar // 3))
        self.bar.configure(cursor='sb_h_double_arrow' if beside else 'sb_v_double_arrow')
        if self.on_arrange:
            self.on_arrange()

    def _drag(self, e):
        if self.beside:
            size = self.winfo_rootx() + self.winfo_width() - e.x_root
        else:
            size = self.winfo_rooty() + self.winfo_height() - e.y_root
        self.chosen[self.beside] = min(self.limits[1], max(self.limits[0], size))
        self.arrange()

    def _reset(self, _e=None):
        self.chosen.pop(self.beside, None)
        self.arrange()


class Labeled(ttk.Frame):
    """A control with its name before it and, if it has one, its unit after it: one piece for a Flow."""

    def __init__(self, parent, label, make, unit=None, gap=5):
        super().__init__(parent)
        self.label = ttk.Label(self, text=label, style='Dim.TLabel')
        self.label.pack(side='left', padx=(0, gap))
        self.control = make(self)
        self.control.pack(side='left', fill='x', expand=True)
        if unit:
            ttk.Label(self, text=unit, style='Dim.TLabel').pack(side='left', padx=(4, 0))
