#!/usr/bin/env python3
"""Synthetic camera for the SITL GUI: what a camera in a vehicle's nose would see, as an RTSP stream.

The picture is rendered on the graphics card: Esri World Imagery draped over terrain heights (the
open Terrarium elevation tiles), under a sun, sky and drifting clouds, and seen through a simulated
camera: a wide-angle lens with its distortion, colour fringes, glare and flare, a sensor with
auto-exposure, rolling shutter and noise, and for the analog mode the faults of a composite video
link. It is encoded as H.264 and served over RTSP to any number of players.

Needs numpy, moderngl, av (PyAV) and Pillow:   pip install numpy moderngl av pillow
"""

import base64
import collections
import fractions
import hashlib
import io
import itertools
import math
import os
import queue
import re
import socket
import struct
import sys
import threading
import time

import av
import numpy as np
import moderngl
from PIL import Image

import sitl_net

USER_AGENT = 'ardupilot-sitl-gui/1.0'
ESRI_TILE = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/%d/%d/%d'
ESRI_NO_DATA = 'f27d9de7f80c13501f470595e327aa6d'    # md5 of Esri's "map data not yet available" tile
TERRARIUM = 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/%d/%d/%d.png'
EARTH_C = 40075016.686       # metres round the equator (Web Mercator)
TILE = 256

# The map around the camera is kept as two stacks of tile mosaics ("clipmaps"), one layer per zoom
# level, every layer N x N tiles wide and moving with the camera: fine levels reach a few hundred
# metres, coarse ones to the horizon.
IMG_ZMAX, IMG_LEVELS, IMG_N = 19, 12, 6      # imagery z19 .. z8
DEM_ZMAX, DEM_LEVELS, DEM_N = 14, 9, 4       # heights z14 .. z6
# A level's pictures are drawn only inside a circle this many tiles in radius, whose centre is up to IMG_AHEAD
# tiles ahead of the camera. Its window of tiles is centred there too and always reaches further: a tile is
# loaded before the circle comes to it, so the picture never waits for one while the vehicle flies or turns.
IMG_REACH, IMG_AHEAD = IMG_N / 2 - 1.0, IMG_N / 2 - 1.25
NO_HEIGHT = -1e6             # in a height mosaic: nothing loaded here (yet)

# The ground is one mesh of rings round the point under the camera, 2.4 % further out each time.
RINGS, SEGMENTS, RING_FIRST, RING_LAST = 540, 720, 0.4, 160000.0
# Where OpenGL is drawn by the processor (a virtual machine, say), all of that takes minutes a picture. There it is
# done lightly: a coarser mesh, plain texture filtering, and edges left jagged.
SOFTWARE = re.compile('llvmpipe|softpipe|swrast|swiftshader|software|microsoft basic|gdi generic', re.I)
LIGHT_RINGS, LIGHT_SEGMENTS = 150, 180
CAMERA_HEIGHT = 0.4          # metres the lens is kept above the ground


def mercator(lat, lon):
    """Web Mercator position, both axes 0..1 (y from the north)."""
    s = math.sin(math.radians(max(-85.05, min(85.05, lat))))
    return (lon + 180.0) / 360.0, 0.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)


# --------------------------------------------------------------------------------------------- tiles

EMPTY = 'empty'      # a tile the server has nothing for


class TileStore:
    """Fetches and decodes map tiles on worker threads, through the disk cache the 2D map uses."""
    MAX_AGE = 30 * 86400

    def __init__(self, cache_dir, workers=10):
        self.dir = cache_dir
        self.lock = threading.Lock()
        self.local = threading.local()
        self.wanted = set()
        self.todo = queue.PriorityQueue()
        self.done = collections.deque()
        self.count = itertools.count()
        self.online = None
        self.threads = [threading.Thread(target=self._work, daemon=True) for _ in range(workers)]
        for t in self.threads:
            t.start()

    def want(self, key, priority):
        """key: (kind, z, x, y), kind 'img' or 'dem'. The lowest priority number is fetched first."""
        with self.lock:
            if key in self.wanted:
                return
            self.wanted.add(key)
        self.todo.put((priority, next(self.count), key))

    def drop(self, key):
        with self.lock:
            self.wanted.discard(key)

    def stop(self):
        with self.lock:
            self.wanted.clear()
        for _ in self.threads:
            self.todo.put((-1, next(self.count), None))

    def _work(self):
        while True:
            key = self.todo.get()[2]
            if key is None:
                return
            with self.lock:
                if key not in self.wanted:      # the camera has moved on
                    continue
                self.wanted.discard(key)
            try:
                data = self.load(key)
            except Exception:
                data = None
            self.done.append((key, data))

    def load(self, key):
        """The decoded tile: a picture as (brightness, colour at half size) bytes, or float32 heights; EMPTY, or None
        if it couldn't be fetched."""
        kind, z, x, y = key
        n = 1 << z
        if not 0 <= y < n:
            return EMPTY
        x %= n
        if kind == 'img':
            url, name = ESRI_TILE % (z, y, x), 'satellite/%d/%d/%d.jpg' % (z, x, y)
        else:
            url, name = TERRARIUM % (z, x, y), 'terrain/%d/%d/%d.png' % (z, x, y)
        path = os.path.join(self.dir, *name.split('/'))
        cached, fresh = b'', False
        try:
            with open(path, 'rb') as f:
                cached = f.read()
            fresh = time.time() - os.path.getmtime(path) < self.MAX_AGE
        except OSError:
            pass
        data = cached if fresh else self._download(url, path) or cached
        if data is EMPTY:
            return EMPTY
        if not data:
            return None
        if kind == 'img' and hashlib.md5(data).hexdigest() == ESRI_NO_DATA:
            return EMPTY
        im = Image.open(io.BytesIO(data))
        if kind == 'img':
            im.draft('YCbCr', (TILE, TILE))        # a JPEG is stored as YCbCr: take it as it is
        if im.size != (TILE, TILE):
            im = im.resize((TILE, TILE), Image.BILINEAR)
        if kind == 'img':
            ycc = np.asarray(im.convert('YCbCr'))
            colour = ycc[:, :, 1:].reshape(TILE // 2, 2, TILE // 2, 2, 2).mean(axis=(1, 3))
            return ycc[:, :, 0].tobytes(), (colour + 0.5).astype(np.uint8).tobytes()
        rgb = np.asarray(im.convert('RGB'), dtype=np.float32)
        heights = rgb[:, :, 0] * 256.0 + rgb[:, :, 1] + rgb[:, :, 2] / 256.0 - 32768.0
        return np.maximum(heights, 0.0)       # the tiles hold the sea floor too: the sea is level

    def _download(self, url, path):
        # One connection per worker and server, kept open: see sitl_net.
        fetcher = self.local.__dict__.get('fetcher')
        if fetcher is None:
            fetcher = self.local.fetcher = sitl_net.Fetcher(USER_AGENT)
        try:
            status, data = fetcher.get(url)
        except OSError:
            self.online = False
            return b''
        self.online = True
        if status in (403, 404):
            return EMPTY
        if status != 200:
            return b''
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + '.tmp%d' % threading.get_ident(), 'wb') as f:
                f.write(data)
            os.replace(path + '.tmp%d' % threading.get_ident(), path)
        except OSError:
            pass
        return data


WANTED, LOADED = 0, 1


class Clipmap:
    """A stack of tile mosaics round the camera, one texture layer per zoom level.

    Tile (x, y) of a level lives in slot (x mod N, y mod N) of its layer, so when the camera moves a
    tile's width only the row of tiles coming into reach is loaded: the rest stay where they are.
    Where a level has no tile (yet), the shaders fall back to the next coarser one.

    Pictures are kept as the JPEG tiles hold them, brightness at full size and colour at half: a third
    of the memory of RGBA, which matters as the stack is the bulk of what the camera takes."""

    def __init__(self, ctx, store, kind, zmax, levels, n, anisotropy=16.0):
        self.store, self.kind, self.zmax, self.levels, self.n = store, kind, zmax, levels, n
        size = (n * TILE, n * TILE, levels)
        self.textures = []

        def layers(size, components, fill, dtype='f1', mipmaps=False):
            tex = ctx.texture_array(size, components, fill, dtype=dtype)
            if mipmaps:
                tex.build_mipmaps(0, 4)
                tex.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
                tex.anisotropy = min(anisotropy, ctx.max_anisotropy)
            else:
                tex.filter = (moderngl.LINEAR, moderngl.LINEAR)
            tex.repeat_x = tex.repeat_y = True
            self.textures.append(tex)
            return tex
        if kind == 'img':
            half = (size[0] // 2, size[1] // 2, levels)
            self.blank = (bytes(TILE * TILE), b'\x80' * (TILE * TILE // 2))
            self.tex = layers(size, 1, bytes(size[0] * size[1] * levels), mipmaps=True)
            self.chroma = layers(half, 2, b'\x80' * (half[0] * half[1] * levels * 2), mipmaps=True)
            self.mask = np.zeros((levels, n, n), np.uint8)      # 255 where a slot holds its tile
            self.have = layers((n, n, levels), 1, self.mask.tobytes())
        else:
            self.blank = np.full((TILE, TILE), NO_HEIGHT, np.float32).tobytes()
            self.tex = layers(size, 1, np.full(size[0] * size[1] * levels, NO_HEIGHT, np.float32).tobytes(), 'f4')
        self.origin = [None] * levels           # each level's window: its north-west tile
        self.eye = [None] * levels              # ... and where the camera is, in tiles
        self.state = [{} for _ in range(levels)]     # (x, y) -> WANTED, LOADED, EMPTY or the time it failed
        self.heights = {}                       # (level, x, y) -> heights, for height()
        self.stale = False                      # the mask and the mipmaps are behind the tiles
        self.mipped = self.retried = 0.0

    def update(self, mx, my, ahead=(0.0, 0.0)):
        """Moves every level's window with the camera: centred on it, or `ahead` of it (tiles east and south),
        so that most of the window lies where the camera looks. Returns, per level, where the camera is: in
        tiles within the texture (x, y) and within the level's window (z, w)."""
        n, now = self.n, time.time()
        out = np.zeros((self.levels, 4), np.float32)
        for i in range(self.levels):
            scale = 1 << (self.zmax - i)
            tx, ty = self.eye[i] = mx * scale, my * scale
            cx, cy = tx + ahead[0], ty + ahead[1]
            o = self.origin[i]
            if o is None or abs(cx - o[0] - n / 2) > 0.75 or abs(cy - o[1] - n / 2) > 0.75:
                o = self._move(i, (round(cx) - n // 2, round(cy) - n // 2))
            out[i] = (tx % n, ty % n, tx - o[0], ty - o[1])
        if now - self.retried > 5:              # ask again for tiles that failed a while ago
            self.retried = now
            for i, state in enumerate(self.state):
                for xy, s in state.items():
                    if isinstance(s, float) and now - s > 20:
                        state[xy] = WANTED
                        self._ask(i, xy)
        return out

    def _slot(self, i, x, y, size=TILE):
        n = self.n
        return (x % n * size, y % n * size, i, size, size, 1)

    def _move(self, i, origin):
        n, z, old = self.n, self.zmax - i, self.state[i]
        self.origin[i] = origin
        new = {}
        for x in range(origin[0], origin[0] + n):
            for y in range(origin[1], origin[1] + n):
                if (x, y) in old:
                    new[(x, y)] = old[(x, y)]
                    continue
                new[(x, y)] = WANTED
                # Blank the slot the tile will come into: what is left there belongs somewhere else.
                if self.kind == 'img':
                    self.tex.write(self.blank[0], viewport=self._slot(i, x, y))
                    self.chroma.write(self.blank[1], viewport=self._slot(i, x, y, TILE // 2))
                    self.mask[i, y % n, x % n] = 0
                else:
                    self.tex.write(self.blank, viewport=self._slot(i, x, y))
                self.stale = True
        for xy in old:
            if xy not in new:
                self.store.drop((self.kind, z) + xy)
                self.heights.pop((i,) + xy, None)
        self.state[i] = new
        for xy, s in new.items():
            if s == WANTED and xy not in old:
                self._ask(i, xy)
        return origin

    def _ask(self, i, xy):
        away = math.hypot(xy[0] + 0.5 - self.eye[i][0], xy[1] + 0.5 - self.eye[i][1]) / self.n
        # Coarse levels first: they cover everything at once, and the finer ones sharpen it from the camera outwards.
        self.store.want((self.kind, self.zmax - i) + xy, self.levels - i + min(away, 0.99))

    def receive(self, key, data):
        _, z, x, y = key
        i, n = self.zmax - z, self.n
        if not 0 <= i < self.levels or self.state[i].get((x, y)) != WANTED:
            return
        if data is None:
            self.state[i][(x, y)] = time.time()
        elif data is EMPTY:
            self.state[i][(x, y)] = EMPTY
        else:
            if self.kind == 'img':
                self.tex.write(data[0], viewport=self._slot(i, x, y))
                self.chroma.write(data[1], viewport=self._slot(i, x, y, TILE // 2))
                self.mask[i, y % n, x % n] = 255
            else:
                self.tex.write(data, viewport=self._slot(i, x, y))
                self.heights[(i, x, y)] = data
            self.state[i][(x, y)] = LOADED
            self.stale = True

    def finish(self):
        """After a batch of tiles: brings the mask and the mipmaps up to date, at most a few times a second."""
        if self.stale and self.kind == 'img' and time.time() - self.mipped > 0.15:
            self.have.write(self.mask.tobytes())
            self.tex.build_mipmaps(0, 4)
            self.chroma.build_mipmaps(0, 4)
            self.stale, self.mipped = False, time.time()

    def loading(self):
        return sum(1 for state in self.state for s in state.values() if s == WANTED)

    def height(self, mx, my):
        """Ground height from the finest level loaded there, or None."""
        for i in range(self.levels):
            scale = 1 << (self.zmax - i)
            tx, ty = mx * scale, my * scale
            a = self.heights.get((i, math.floor(tx), math.floor(ty)))
            if a is not None:
                return tile_height(a, tx % 1, ty % 1)
        return None

    def release(self):
        for tex in self.textures:
            tex.release()


def tile_height(a, u, v):
    """Height at a place in a tile (0..1 from its north-west corner), between its four nearest samples."""
    x, y = min(max(u * TILE - 0.5, 0.0), TILE - 1.0), min(max(v * TILE - 0.5, 0.0), TILE - 1.0)
    i, j = min(int(x), TILE - 2), min(int(y), TILE - 2)
    fx, fy = x - i, y - j
    top = a[j, i] + (a[j, i + 1] - a[j, i]) * fx
    low = a[j + 1, i] + (a[j + 1, i + 1] - a[j + 1, i]) * fx
    return float(top + (low - top) * fy)


def noise_texture(n=512, seed=11):
    """Four tiling noise patterns in one RGBA picture: R clouds, G finer detail, B grain, A broad blotches."""
    rng = np.random.default_rng(seed)
    f = np.hypot(np.fft.rfftfreq(n)[None, :], np.fft.fftfreq(n)[:, None])
    f[0, 0] = 1.0
    out = []
    for beta in (1.75, 1.2, 0.0, 2.3):
        if beta == 0.0:
            out.append(rng.random((n, n)))
            continue
        spectrum = (rng.normal(size=f.shape) + 1j * rng.normal(size=f.shape)) / f ** beta
        spectrum[0, 0] = 0.0
        img = np.fft.irfft2(spectrum, (n, n))
        lo, hi = np.percentile(img, (0.5, 99.5))
        out.append(np.clip((img - lo) / (hi - lo), 0.0, 1.0))
    return (np.dstack(out) * 255.0).astype(np.uint8)


# --------------------------------------------------------------------------------------------- shaders

GLSL = '''#version 330
#define IMG_ZMAX %d
#define IMG_LEVELS %d
#define IMG_N %d.0
#define DEM_ZMAX %d
#define DEM_LEVELS %d
#define DEM_N %d.0
const float EARTH_R = 6371000.0;
''' % (IMG_ZMAX, IMG_LEVELS, IMG_N, DEM_ZMAX, DEM_LEVELS, DEM_N)

# Light is linear here: 1.0 is about a white wall in the sun. The camera pass exposes and tone-maps it.
SCENE = GLSL + '''
uniform vec3 u_sun;        // towards the sun: east, north, up
uniform vec3 u_cam;        // the camera: metres east and north of a fixed point, metres above sea level
uniform vec4 u_cloud;      // cloud base (m above sea level), how much of the sky is cloud, drift so far (m east, north)
uniform sampler2D u_noise;

vec3 skyColor(vec3 d) {
    float up = clamp(d.z, 0.0, 1.0), mu = dot(d, u_sun);
    // deep blue overhead, pale and bright towards the horizon, where the path through the air is long
    vec3 c = mix(vec3(0.12, 0.28, 0.66), vec3(0.52, 0.68, 0.92), pow(1.0 - up, 3.5));
    c = mix(c, vec3(0.88, 0.91, 0.95), pow(1.0 - up, 12.0) * 0.9);
    // haze scatters sunlight forward: the sky is brighter and warmer round the sun
    float g = max(mu, 0.0);
    c += vec3(1.0, 0.86, 0.66) * (0.16 * pow(g, 3.0) + 0.9 * pow(g, 18.0) + 5.0 * pow(g, 260.0));
    return c * (0.90 + 0.12 * mu * mu);
}

float cloudCover(vec2 p) {      // 0..1 over a point of the cloud layer
    vec2 q = (p + u_cloud.zw) / 14000.0;
    float shape = texture(u_noise, q).r + (texture(u_noise, q * 3.1 + 0.31).r - 0.5) * 0.30
                  + (texture(u_noise, q * 11.0 + 0.57).g - 0.5) * 0.07;
    float edge = 1.0 - u_cloud.y - (texture(u_noise, q * 0.13 + 0.71).a - 0.5) * 0.4;
    return smoothstep(edge, edge + 0.30, shape);
}
'''

SKY_VERT = '''#version 330
in vec2 in_pos;
out vec2 v_ndc;
void main() {
    v_ndc = in_pos;
    gl_Position = vec4(in_pos, 0.0, 1.0);
}
'''

SKY_FRAG = SCENE + '''
uniform vec3 u_right, u_up, u_fwd;      // the picture's axes; right and up reach to its edges
in vec2 v_ndc;
out vec4 f_color;
void main() {
    vec3 d = normalize(u_fwd + v_ndc.x * u_right + v_ndc.y * u_up);
    float mu = dot(d, u_sun);
    vec3 c = skyColor(d);
    // The cloud layer is a shell round the Earth: it comes down to the horizon instead of running on for ever.
    float dz = max(u_cloud.x - u_cam.z, 1.0);
    float t = -EARTH_R * d.z + sqrt(EARTH_R * EARTH_R * d.z * d.z + 2.0 * EARTH_R * dz + dz * dz);
    vec2 at = u_cam.xy + d.xy * t;
    float cover = cloudCover(at);
    // Lit from the sun's side: where there is less cloud that way, this part catches the light.
    float lit = clamp(0.55 + (cover - cloudCover(at + u_sun.xy * 500.0)) * 1.6, 0.0, 1.0);
    float thick = smoothstep(0.1, 1.0, cover);
    vec3 cloud = mix(vec3(0.50, 0.56, 0.66), vec3(1.45, 1.42, 1.36), lit * (1.0 - 0.45 * thick));   // from below: grey bases
    cloud += vec3(1.0, 0.9, 0.72) * pow(max(mu, 0.0), 10.0) * (1.0 - thick) * 2.2;   // thin cloud glows against the sun
    float far = 1.0 - exp(-t / 50000.0);
    cloud = mix(cloud, skyColor(normalize(vec3(d.xy, 0.0))), far);
    c = mix(c, cloud, cover * (1.0 - 0.6 * far));
    float through = 1.0 - cover * 0.97;
    // the sun's disc, far brighter than anything else: the lens and the sensor make the rest of it
    c += vec3(1.0, 0.94, 0.82) * 300.0 * smoothstep(0.999976, 0.999990, mu) * through;
    f_color = vec4(c, through);       // alpha: how much of the sun shows here (the ground writes 0)
}
'''

GROUND_VERT = SCENE + '''
uniform mat4 u_view_proj;        // of places relative to the camera
uniform float u_inv_s;           // Mercator units to a metre, here
uniform float u_dem_texel;       // metres between height samples at the finest level
uniform float u_ground;          // the height where none is loaded
uniform sampler2DArray u_dem;
uniform vec4 u_dem_lv[DEM_LEVELS];
in vec2 in_en;                   // metres east and north of the camera
out vec2 v_en;
out vec3 v_rel;
out vec3 v_normal;

float demLevel(int first, vec2 dm) {        // from this level, or the next coarser one that is loaded there
    for (int i = first; i < DEM_LEVELS; i++) {
        float s = exp2(float(DEM_ZMAX - i));
        vec2 w = u_dem_lv[i].zw + dm * s;
        if (min(w.x, w.y) > 0.01 && max(w.x, w.y) < DEM_N - 0.01) {
            float h = textureLod(u_dem, vec3((u_dem_lv[i].xy + dm * s) / DEM_N, float(i)), 0.0).r;
            if (h > -2000.0) return h;
        }
    }
    return u_ground;
}
float height(vec2 en, float lod) {
    vec2 dm = en * vec2(u_inv_s, -u_inv_s);
    int i = clamp(int(lod), 0, DEM_LEVELS - 1);
    return mix(demLevel(i, dm), demLevel(min(i + 1, DEM_LEVELS - 1), dm), lod - float(i));
}
void main() {
    // Heights as coarse as the mesh is here, blended between two levels so the ground doesn't step.
    float r = length(in_en);
    float lod = clamp(log2(max(r * 0.006 / u_dem_texel, 1.0)), 0.0, float(DEM_LEVELS - 1));
    float h = height(in_en, lod);
    float e = u_dem_texel * exp2(lod);
    v_normal = vec3(h - height(in_en + vec2(e, 0.0), lod), h - height(in_en + vec2(0.0, e), lod), e);
    v_en = in_en;
    v_rel = vec3(in_en, h - r * r / (2.0 * EARTH_R) - u_cam.z);      // the Earth curves away
    gl_Position = u_view_proj * vec4(v_rel, 1.0);
}
'''

GROUND_FRAG = SCENE + '''
uniform float u_inv_s;
uniform float u_sharp;
uniform sampler2DArray u_luma, u_chroma, u_have;
uniform vec4 u_img_lv[IMG_LEVELS];
uniform vec3 u_reach;            // the circle each level is drawn in: its centre from the camera, its radius (tiles)
in vec2 v_en;
in vec3 v_rel;
in vec3 v_normal;
out vec4 f_color;

vec4 imagery(int first, vec2 dm, vec2 gx, vec2 gy) {
    for (int i = first; i < IMG_LEVELS; i++) {
        float s = exp2(float(IMG_ZMAX - i));
        vec2 w = u_img_lv[i].zw + dm * s;
        if (length(dm * s - u_reach.xy) < u_reach.z && min(w.x, w.y) > 0.02 && max(w.x, w.y) < IMG_N - 0.02) {
            // u_have is 1 over a slot that holds its tile; read smoothly it falls off towards a neighbour that
            // doesn't, and the level is left a few texels before that edge, where the filter would reach across.
            vec3 at = vec3((u_img_lv[i].xy + dm * s) / IMG_N, float(i));
            if (textureLod(u_have, at, 0.0).r > 0.53) {
                float y = textureGrad(u_luma, at, gx * (s / IMG_N), gy * (s / IMG_N)).r;
                vec2 c = textureGrad(u_chroma, at, gx * (s / IMG_N), gy * (s / IMG_N)).rg - 0.50196;
                return vec4(y + 1.402 * c.y, y - 0.344136 * c.x - 0.714136 * c.y, y + 1.772 * c.x, 1.0);
            }
        }
    }
    return vec4(0.0);
}
void main() {
    // The level whose texels are about a pixel wide across the view; along it the card's anisotropic filter takes over.
    vec2 dm = v_en * vec2(u_inv_s, -u_inv_s);
    vec2 gx = dFdx(dm), gy = dFdy(dm);
    float texels = exp2(float(IMG_ZMAX)) * 256.0;
    float major = max(length(gx), length(gy)) * texels;
    float minor = abs(gx.x * gy.y - gx.y * gy.x) * texels * texels / max(major, 1e-9);
    float fine = log2(max(max(minor, major / 16.0), 1e-5)) + u_sharp;      // below 0: closer than the finest picture
    // ... but no finer than the first level whose circle reaches here; towards its edge that one fades into the next.
    float reach = float(IMG_LEVELS - 1);
    for (int k = 0; k < IMG_LEVELS; k++) {
        float edge = length(dm * exp2(float(IMG_ZMAX - k)) - u_reach.xy) / u_reach.z;
        if (edge < 1.0) {
            reach = float(k) + smoothstep(0.7, 1.0, edge);
            break;
        }
    }
    // Pixels just off a triangle's edge are worked out too, and may have no slope to speak of: not a number, which as
    // a whole one is anything. Kept in range, or a loop from minus two billion would never end.
    if (!(fine > -100.0 && fine < 100.0)) fine = 0.0;
    float lod = clamp(max(fine, reach), 0.0, float(IMG_LEVELS - 1));
    int i = clamp(int(lod), 0, IMG_LEVELS - 1);
    vec4 img = imagery(i, dm, gx, gy);
    if (lod - float(i) > 0.02) img = mix(img, imagery(min(i + 1, IMG_LEVELS - 1), dm, gx, gy), lod - float(i));

    vec2 wp = u_cam.xy + v_en;
    vec3 albedo;
    if (img.a > 0.5) {
        albedo = pow(max(img.rgb / img.a, 0.0), vec3(2.2));
    } else {                      // no picture (yet): bare ground with a 100 m and 1 km grid
        vec2 a = abs(fract(wp / 100.0 - 0.5) - 0.5) / max(fwidth(wp / 100.0), 1e-6);
        vec2 b = abs(fract(wp / 1000.0 - 0.5) - 0.5) / max(fwidth(wp / 1000.0), 1e-6);
        float line = max(0.5 * clamp(1.0 - min(a.x, a.y), 0.0, 1.0) * (1.0 - smoothstep(0.1, 0.4, fwidth(wp.x / 100.0))),
                         clamp(1.5 - min(b.x, b.y), 0.0, 1.0));
        albedo = mix(vec3(0.045, 0.055, 0.050), vec3(0.11, 0.13, 0.12), line);
    }
    // Close to the ground a texel of the picture covers many pixels: give it grain, so it reads as ground and not blur.
    float close = clamp(-fine * 0.4, 0.0, 1.0);
    float grain = texture(u_noise, wp * 0.021).g * 0.22 + texture(u_noise, wp * 0.13).g * 0.30
                  + texture(u_noise, wp * 0.9).g * 0.30 + texture(u_noise, wp * 5.3).g * 0.18;
    albedo *= 1.0 + close * (grain - 0.5) * 1.8;

    // The pictures were taken in sunshine, so slopes are only nudged towards or away from the sun. Clouds shade them.
    vec3 n = normalize(v_normal);
    float relief = mix(1.0, clamp(dot(n, u_sun) / u_sun.z, 0.3, 1.6), 0.6);
    float z = u_cam.z + v_rel.z;
    float shadow = 1.0 - 0.62 * cloudCover(wp + u_sun.xy * ((u_cloud.x - z) / u_sun.z));
    vec3 c = albedo * 3.4 * (vec3(1.0, 0.95, 0.87) * relief * shadow * 0.80 + vec3(0.50, 0.62, 0.80) * 0.24);

    // Air between here and there: it dims what is far, blue first, and adds its own light.
    float dist = length(v_rel);
    vec3 keep = exp(-dist * vec3(0.85, 1.2, 1.9) / 36000.0);
    c = c * keep + skyColor(normalize(vec3(v_rel.xy, 0.0))) * (1.0 - keep);
    f_color = vec4(c, 0.0);
}
'''

QUAD_VERT = '''#version 330
in vec2 in_pos;
out vec2 v_uv;
void main() {
    v_uv = in_pos * 0.5 + 0.5;
    gl_Position = vec4(in_pos, 0.0, 1.0);
}
'''

# What is brighter than the sensor can hold, at a quarter of the size: the start of the glow round bright things.
BRIGHT_FRAG = '''#version 330
uniform sampler2D u_tex;
uniform vec2 u_px;           // a pixel of u_tex
uniform float u_exposure;
uniform float u_knee;
in vec2 v_uv;
out vec4 f_color;
void main() {
    vec3 c = vec3(0.0);
    for (int i = 0; i < 4; i++) {
        vec2 o = vec2(float(i % 2) * 2.0 - 1.0, float(i / 2) * 2.0 - 1.0);
        c += texture(u_tex, v_uv + o * u_px).rgb;
    }
    c = max(c * 0.25 * u_exposure - u_knee, 0.0);
    f_color = vec4(min(c, vec3(40.0)), 1.0);
}
'''

SHRINK_FRAG = '''#version 330
uniform sampler2D u_tex;
uniform vec2 u_px;
in vec2 v_uv;
out vec4 f_color;
void main() {
    vec3 c = vec3(0.0);
    for (int i = 0; i < 4; i++) {
        vec2 o = vec2(float(i % 2) * 2.0 - 1.0, float(i / 2) * 2.0 - 1.0);
        c += texture(u_tex, v_uv + o * u_px).rgb;
    }
    f_color = vec4(c * 0.25, 1.0);
}
'''

BLUR_FRAG = '''#version 330
uniform sampler2D u_tex;
uniform vec2 u_step;         // a pixel along the blur
in vec2 v_uv;
out vec4 f_color;
void main() {
    vec3 c = texture(u_tex, v_uv).rgb * 0.2270270;
    c += (texture(u_tex, v_uv + u_step * 1.3846154).rgb + texture(u_tex, v_uv - u_step * 1.3846154).rgb) * 0.3162162;
    c += (texture(u_tex, v_uv + u_step * 3.2307692).rgb + texture(u_tex, v_uv - u_step * 3.2307692).rgb) * 0.0702703;
    f_color = vec4(c, 1.0);
}
'''

# The camera: lens, shutter and sensor. Turns the scene's light into the picture a camera would give.
CAMERA_VERT = '''#version 330
uniform sampler2D u_scene;
uniform vec3 u_sun_uv;       // the sun in the scene picture (0..1, may be outside it); z: 1 if it is in front of the lens
in vec2 in_pos;
out vec2 v_q;
flat out float v_sun;        // how much of the sun reaches the lens: 0 behind a hill, less behind cloud
void main() {
    float seen = 0.0;
    for (int i = 0; i < 12; i++) {
        float a = float(i) * 2.399963, r = sqrt((float(i) + 0.5) / 12.0) * 0.006;
        seen += textureLod(u_scene, clamp(u_sun_uv.xy + vec2(cos(a), sin(a) * 1.6) * r, 0.002, 0.998), 0.0).a;
    }
    vec2 outside = max(abs(u_sun_uv.xy - 0.5) - 0.5, 0.0);
    v_sun = seen / 12.0 * exp(-dot(outside, outside) * 14.0) * u_sun_uv.z;
    v_q = in_pos;
    gl_Position = vec4(in_pos, 0.0, 1.0);
}
'''

CAMERA_FRAG = '''#version 330
uniform sampler2D u_scene, u_glow1, u_glow2, u_noise;
uniform vec2 u_tan;          // the picture's half width and height, as tangents of angles at the middle of the lens
uniform vec2 u_src_tan;      // ... of the scene picture, which reaches further out
uniform vec3 u_lens;         // barrel distortion k1, k2; colour fringing
uniform vec3 u_turn;         // how far the camera turns while the sensor is read out: about its right, up and back (rad)
uniform vec3 u_shake;        // airframe vibration: amplitude (tan units), cycles down the picture, phase
uniform float u_exposure;
uniform vec2 u_sun_q;        // the sun in the picture (same units as v_q * u_tan)
uniform vec4 u_look;         // saturation, sensor noise, vertical smear (CCD), vignette
uniform vec2 u_seed;
in vec2 v_q;
flat in float v_sun;
out vec4 f_color;

vec2 sceneUV(vec2 p, float scale) {      // where the lens takes a point of the picture from
    float r2 = dot(p, p);
    return p * (1.0 + u_lens.x * r2 + u_lens.y * r2 * r2) * scale / u_src_tan * 0.5 + 0.5;
}
float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}
float spot(vec2 p, vec2 at, float size, float soft) {
    return 1.0 - smoothstep(size * (1.0 - soft), size, length(p - at));
}
float ring(vec2 p, vec2 at, float size, float width) {
    float d = (length(p - at) - size) / width;
    return exp(-d * d);
}
// Sunlight bouncing about inside the lens: a veil and rays round the sun, and ghosts strung along the line
// from it through the middle of the picture.
vec3 flare(vec2 p, vec2 s) {
    vec2 d = p - s;
    float r = length(d), a = atan(d.y, d.x);
    vec3 c = vec3(1.0, 0.90, 0.74) * (0.05 / (0.02 + r * r * 5.0) + 0.035 * exp(-r * 1.1));
    float rays = pow(abs(cos(a * 3.0 + 0.6)), 140.0) + 0.35 * pow(abs(cos(a * 3.0 + 2.17)), 60.0);
    c += vec3(1.0, 0.86, 0.66) * rays * 0.30 * exp(-r * 4.5);
    c += vec3(0.30, 0.50, 1.00) * spot(p, s * -0.32, 0.10, 0.7) * 0.050;
    c += vec3(1.00, 0.55, 0.22) * spot(p, s * -0.55, 0.045, 0.35) * 0.090;
    c += vec3(0.35, 1.00, 0.55) * spot(p, s * -0.83, 0.15, 0.25) * 0.028;
    c += vec3(0.85, 0.45, 1.00) * ring(p, s * -1.25, 0.26, 0.018) * 0.060;
    c += vec3(1.00, 0.80, 0.45) * spot(p, s * 0.42, 0.030, 0.5) * 0.090;
    c += vec3(0.45, 0.75, 1.00) * spot(p, s * 0.16, 0.070, 0.6) * 0.040;
    c += vec3(1.00, 0.35, 0.25) * ring(p, s, 0.42, 0.012) * 0.022 + vec3(0.25, 0.45, 1.00) * ring(p, s, 0.45, 0.014) * 0.020;
    // smears and dust on the glass light up near the sun
    float dirt = pow(texture(u_noise, p * 0.23 + 0.4).a, 3.0) * 0.5 + pow(texture(u_noise, p * 2.3).g, 9.0) * 1.2;
    c += vec3(1.0, 0.92, 0.80) * dirt * 0.07 * exp(-r * 2.6);
    c += vec3(1.0) * u_look.z * exp(-pow(d.x / 0.014, 2.0));      // a CCD smears a bright light down its column
    return c;
}
void main() {
    vec2 p = v_q * u_tan;
    float r2 = dot(p, p);
    // Rolling shutter: rows are read one after the other, so each sees the world a little later.
    float row = 0.5 - 0.5 * v_q.y - 0.5;                       // -0.5 at the top, 0.5 at the bottom
    vec3 turn = u_turn * row;
    turn.x += u_shake.x * sin(6.2832 * (u_shake.y * row + u_shake.z));
    turn.z += u_shake.x * 2.0 * sin(6.2832 * (u_shake.y * row * 1.31 + u_shake.z * 1.7));
    vec2 moved = vec2(-turn.y - turn.z * p.y + p.x * (turn.x * p.y - turn.y * p.x),
                      turn.z * p.x + turn.x + p.y * (turn.x * p.y - turn.y * p.x));
    p -= moved;

    vec3 c;
    c.r = texture(u_scene, sceneUV(p, 1.0 + u_lens.z)).r;
    c.g = texture(u_scene, sceneUV(p, 1.0)).g;
    c.b = texture(u_scene, sceneUV(p, 1.0 - u_lens.z)).b;
    c *= u_exposure;
    vec2 uv = sceneUV(p, 1.0);
    c += texture(u_glow1, uv).rgb * 0.30 + texture(u_glow2, uv).rgb * 0.55;      // light spilling round bright things
    c += flare(p, u_sun_q) * v_sun * u_exposure * 7.0;
    c *= 1.0 - u_look.w * smoothstep(0.0, 1.0, r2 / dot(u_tan, u_tan));          // the corners of a wide lens are darker

    // The sensor's response: highlights roll off into white, then gamma.
    c = 1.0 - exp(-c * 1.35);
    c = pow(clamp(c, 0.0, 1.0), vec3(1.0 / 2.2));
    float grey = dot(c, vec3(0.299, 0.587, 0.114));
    c = mix(vec3(grey), c, u_look.x);
    // sensor noise, stronger in the shadows
    vec2 px = gl_FragCoord.xy + u_seed;
    c += (vec3(hash(px), hash(px + 17.3), hash(px + 41.7)) - 0.5) * u_look.y * (1.5 - grey);
    f_color = vec4(clamp(c, 0.0, 1.0), 1.0);
}
'''

# The link: what composite video over a radio does to the picture, worse as the signal weakens.
ANALOG_FRAG = '''#version 330
uniform sampler2D u_tex;
uniform vec2 u_size;         // the picture, pixels
uniform float u_weak;        // 0 a clean signal .. 1 and over: lost in the noise
uniform float u_roll;        // how far the picture has rolled (vertical hold), 0..1
uniform float u_time;
uniform vec4 u_rand;         // fresh every frame
in vec2 v_uv;
out vec4 f_color;

float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}
float wander(float x) {      // smooth noise, 0..1
    float i = floor(x), f = fract(x);
    return mix(hash(vec2(i, 3.7)), hash(vec2(i + 1.0, 3.7)), f * f * (3.0 - 2.0 * f));
}
float luma(vec2 at) { return dot(texture(u_tex, at).rgb, vec3(0.299, 0.587, 0.114)); }
vec2 chroma(vec2 at) {
    vec3 c = texture(u_tex, at).rgb;
    return vec2(dot(c, vec3(0.596, -0.274, -0.322)), dot(c, vec3(0.211, -0.523, 0.312)));
}
void main() {
    float weak = u_weak, bad = weak * weak;
    vec2 px = vec2(1.0 / u_size.x, 0.0);
    // Vertical hold: a weak signal lets the picture roll, with the black bar between frames crossing it.
    float v = fract(1.0 - v_uv.y + u_roll + (u_rand.x - 0.5) * 0.012 * bad);
    float line = floor(v * u_size.y);
    float blank = u_roll > 0.0 ? 1.0 - smoothstep(0.018, 0.028, min(v, 1.0 - v)) : 0.0;
    // Horizontal hold: every line starts a little early or late; bands tear sideways when sync goes.
    float x = v_uv.x + (hash(vec2(line, u_rand.y * 91.0)) - 0.5) * 0.0045 * bad
              + sin(v * 9.0 + u_time * 2.3) * 0.003 * weak;
    float band = floor(v * 12.0 + u_rand.z * 12.0);
    float torn = step(1.0 - 0.55 * smoothstep(0.55, 1.15, weak), hash(vec2(band, floor(u_time * 8.0) + 0.5)));
    x += torn * (hash(vec2(band, u_rand.w * 13.0)) - 0.35) * 0.14;
    vec2 at = vec2(x, 1.0 - v);

    // Luma has about 4 MHz to itself: soft, with a little ringing at edges. Colour has far less, and lags.
    float y0 = luma(at), ya = luma(at + px * 1.3), yb = luma(at - px * 1.3);
    float y = y0 * 0.56 + (ya + yb) * 0.30 - (luma(at + px * 3.3) + luma(at - px * 3.3)) * 0.08;
    vec2 c = (chroma(at - px * 1.0) * 0.30 + chroma(at - px * 4.0) * 0.26 + chroma(at + px * 2.0) * 0.22
              + chroma(at - px * 7.5) * 0.14 + chroma(at + px * 5.5) * 0.08);
    // fine detail leaks into the colour signal as a crawling rainbow
    float fine = abs(y0 - 0.5 * (ya + yb));
    float sub = x * u_size.x * 2.1 + line * 3.14159 + u_rand.x * 6.28;
    c += fine * 1.1 * vec2(sin(sub), cos(sub));
    // an echo off the ground or a building, a little late
    float echo = 0.24 * smoothstep(0.12, 0.7, weak) * (0.55 + 0.45 * sin(u_time * 0.9));
    y += echo * (luma(at - vec2(0.031 + 0.004 * sin(u_time * 0.6), 0.0)) - 0.35);

    // The receiver turns its gain up as the signal fades: the picture washes out and the noise comes up.
    float fade = smoothstep(0.55, 1.25, weak);
    y = mix(y, 0.5, fade * 0.78);
    float bar = fract(v * 0.9 - u_time * 0.21);                      // a band of worse noise drifting down the picture
    bar = smoothstep(0.0, 0.07, bar) * (1.0 - smoothstep(0.07, 0.22, bar));
    float amount = (0.035 + 0.85 * bad) * (1.0 + 2.2 * bar * weak);
    vec2 cell = vec2(floor(x * u_size.x / 1.6), line);
    y += (hash(cell + u_rand.xy * 517.0) - 0.5) * amount * 1.5 - bar * weak * 0.05;
    // interference from another transmitter: a fine diagonal weave that comes and goes
    y += sin(x * u_size.x * 0.83 + line * 0.61 + u_time * 37.0) * 0.045 * smoothstep(0.2, 0.8, weak)
         * wander(u_time * 0.7 + 3.0);
    // sparkles: impulse noise, each a white streak that trails off to the right; and whole lines dropping out
    float along = x * u_size.x / 14.0 + hash(vec2(line, 1.0)) * 14.0;
    float spark = step(1.0 - 0.02 * bad, hash(vec2(floor(along), line) + u_rand.zw * 211.0));
    y = mix(y, 0.97, spark * 0.9 * pow(1.0 - fract(along), 1.5 + 4.0 * hash(vec2(line, floor(along)))));
    float drop = step(1.0 - 0.03 * bad * weak, hash(vec2(line, u_rand.w * 77.0)));
    y = mix(y, hash(vec2(line, u_rand.x)) > 0.5 ? 0.92 : 0.06, drop * 0.85);

    // Colour needs a clean reference burst: its hue swings, then the set gives up and shows black and white.
    float hue = ((wander(line * 0.11 + u_time * 6.0) - 0.5) * 3.0 + (hash(vec2(line, u_rand.z * 37.0)) - 0.5) * 0.8) * bad;
    c = mat2(cos(hue), -sin(hue), sin(hue), cos(hue)) * c;
    c *= 0.92 * (1.0 - smoothstep(0.6, 1.0, weak));
    vec2 wide = vec2(floor(x * u_size.x / 5.0), line);
    c += (vec2(hash(wide + u_rand.yz * 131.0), hash(wide + u_rand.wx * 173.0)) - 0.5) * amount * 0.55 * (1.0 - fade);

    vec3 rgb = vec3(y + 0.956 * c.x + 0.621 * c.y, y - 0.272 * c.x - 0.647 * c.y, y - 1.106 * c.x + 1.703 * c.y);
    rgb = mix(rgb, vec3(0.02 + 0.05 * hash(cell + 7.0)), blank);
    f_color = vec4(clamp(rgb * 0.94 + 0.03, 0.0, 1.0), 1.0);
}
'''

# The picture as the planes of a YUV 4:2:0 frame, laid out as the encoder takes them: H rows of Y, then
# H/4 rows that each hold two rows of U side by side, then the same of V.
PACK_FRAG = '''#version 330
uniform sampler2D u_tex;
uniform vec2 u_size;
uniform vec3 u_k;            // the luma weights of the colour matrix (BT.601 or BT.709)
out vec4 f_color;
void main() {
    vec2 f = gl_FragCoord.xy - 0.5;
    float value;
    if (f.y < u_size.y) {
        value = 16.0 + 219.0 * dot(texelFetch(u_tex, ivec2(f.x, u_size.y - 1.0 - f.y), 0).rgb, u_k);
    } else {
        float k = f.y - u_size.y, half_w = u_size.x * 0.5;
        bool is_v = k >= u_size.y * 0.25;
        if (is_v) k -= u_size.y * 0.25;
        bool second = f.x >= half_w;
        vec2 at = vec2(second ? f.x - half_w : f.x, 2.0 * k + (second ? 1.0 : 0.0));
        vec3 c = texture(u_tex, vec2((2.0 * at.x + 1.0) / u_size.x, 1.0 - (2.0 * at.y + 1.0) / u_size.y)).rgb;
        float y = dot(c, u_k);
        value = 128.0 + 112.0 * (is_v ? (c.r - y) / (1.0 - u_k.r) : (c.b - y) / (1.0 - u_k.b));
    }
    f_color = vec4(value / 255.0);
}
'''

# A smaller copy of the picture, top row first, for the GUI's preview.
COPY_FRAG = '''#version 330
uniform sampler2D u_tex;
in vec2 v_uv;
out vec4 f_color;
void main() {
    f_color = texture(u_tex, vec2(v_uv.x, 1.0 - v_uv.y));
}
'''

# --------------------------------------------------------------------------------------------- renderer

FPS = 30                             # pictures a second, unless another of RATES is chosen
RATES = tuple(range(15, 61, 5))
# size; the lens: vertical field of view at its centre (degrees), barrel distortion, colour fringing; the sensor:
# saturation, noise, how much a bright light smears down its column, corner darkening, read-out time; the encoder's
# bit rate at 30 pictures a second.
MODES = collections.OrderedDict((
    ('Analog 480p', dict(size=(640, 480), analog=True, vfov=76.0, k1=0.20, k2=0.04, fringe=0.0045, saturation=0.86,
                         grain=0.030, smear=0.035, vignette=0.36, readout=0.010, bitrate=5000000)),
    ('Digital 720p', dict(size=(1280, 720), analog=False, vfov=64.0, k1=0.12, k2=0.015, fringe=0.0018, saturation=1.10,
                          grain=0.016, smear=0.0, vignette=0.18, readout=0.016, bitrate=6000000)),
    ('Digital 1080p', dict(size=(1920, 1080), analog=False, vfov=64.0, k1=0.12, k2=0.015, fringe=0.0018, saturation=1.10,
                           grain=0.014, smear=0.0, vignette=0.18, readout=0.016, bitrate=10000000)),
))
SUN_ELEVATION = 40.0
CLOUD_BASE = 2400.0          # metres above the ground at the camera
CLOUD_COVER = 0.42


def camera_axes(roll, pitch, yaw):
    """Rows: right, up, back of a camera looking along the body's nose (east, north, up; angles in radians)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array(((sy * sp * sr + cy * cr, cy * sp * sr - sy * cr, -cp * sr),
                     (cy * sr - sy * sp * cr, -sy * sr - cy * sp * cr, cp * cr),
                     (-sy * cp, -cy * cp, -sp)))


def ground_mesh(rings=RINGS, segments=SEGMENTS):
    """Rings of vertices round the camera and their triangles, the furthest ring first."""
    radii = RING_FIRST * (RING_LAST / RING_FIRST) ** (np.arange(rings) / (rings - 1.0))
    angle = np.arange(segments) * (2 * np.pi / segments)
    en = np.zeros((rings * segments + 1, 2), np.float32)
    en[:-1, 0] = (radii[:, None] * np.sin(angle)[None, :]).ravel()
    en[:-1, 1] = (radii[:, None] * np.cos(angle)[None, :]).ravel()
    k = np.arange(rings - 2, -1, -1)[:, None] * segments
    j = np.arange(segments)[None, :]
    j1 = (j + 1) % segments
    a, b, c, d = k + j, k + j1, k + segments + j, k + segments + j1
    bands = np.stack((a, d, c, a, b, d), axis=-1)            # counter-clockwise seen from above
    fan = np.stack((np.full(segments, rings * segments), j1[0], j[0]), axis=-1)
    return en, np.concatenate((bands.ravel(), fan.ravel())).astype(np.uint32), radii


def put(prog, **values):
    for name, value in values.items():
        u = prog.get(name, None)
        if u is None:               # the compiler dropped a uniform it found unused
            continue
        if isinstance(value, np.ndarray):
            u.write(value.astype(np.float32).tobytes())
        else:
            u.value = value


class Renderer:
    """Draws the camera's picture. Everything here belongs to the thread that made the OpenGL context."""

    def __init__(self, ctx, store, light=None):
        """light: draw it cheaply (None: if the processor has to draw it, see SOFTWARE)."""
        self.ctx, self.store = ctx, store
        self.name = ctx.info.get('GL_RENDERER', '')
        self.light = bool(SOFTWARE.search(self.name)) if light is None else light
        self.rings, self.segments = (LIGHT_RINGS, LIGHT_SEGMENTS) if self.light else (RINGS, SEGMENTS)
        self.img = Clipmap(ctx, store, 'img', IMG_ZMAX, IMG_LEVELS, IMG_N, 1.0 if self.light else 16.0)
        self.dem = Clipmap(ctx, store, 'dem', DEM_ZMAX, DEM_LEVELS, DEM_N)
        self.noise = ctx.texture((512, 512), 4, noise_texture().tobytes())
        self.noise.build_mipmaps()
        self.noise.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
        # (no anisotropic filter in software: Mesa's of 2023, in Ubuntu 22.04, all but never finishes with the far ground)
        self.noise.anisotropy = 1.0 if self.light else min(8.0, ctx.max_anisotropy)
        en, index, self.radii = ground_mesh(self.rings, self.segments)
        tri = ctx.buffer(np.array((-1, -1, 3, -1, -1, 3), np.float32).tobytes())
        self.progs, self.vaos = {}, {}
        for name, vert, frag in (('sky', SKY_VERT, SKY_FRAG), ('bright', QUAD_VERT, BRIGHT_FRAG),
                                 ('shrink', QUAD_VERT, SHRINK_FRAG), ('blur', QUAD_VERT, BLUR_FRAG),
                                 ('camera', CAMERA_VERT, CAMERA_FRAG), ('analog', QUAD_VERT, ANALOG_FRAG),
                                 ('pack', QUAD_VERT, PACK_FRAG), ('copy', QUAD_VERT, COPY_FRAG)):
            self.progs[name] = ctx.program(vertex_shader=vert, fragment_shader=frag)
            self.vaos[name] = ctx.vertex_array(self.progs[name], [(tri, '2f', 'in_pos')])
        # (without the anisotropic filter a level has to be chosen by a texel's long side, or it glitters)
        self.progs['ground'] = ctx.program(vertex_shader=GROUND_VERT, fragment_shader=GROUND_FRAG.replace(
            'major / 16.0', 'major / 2.0' if self.light else 'major / 16.0'))
        self.vaos['ground'] = ctx.vertex_array(self.progs['ground'], [(ctx.buffer(en.tobytes()), '2f', 'in_en')],
                                               index_buffer=ctx.buffer(index.tobytes()), index_element_size=4)
        self.mode = None
        self.targets = []
        self.small_target = None
        self.exposure = 0.6
        self.anchor = None            # Mercator position the clouds and the ground's grain are laid out from
        self.drift = np.zeros(2)      # how far the wind has carried the clouds
        self.last_axes = None
        self.ground = 0.0
        self.roll, self.rolling = 0.0, 0.0
        self.rng = np.random.default_rng()
        self.clock = 0.0

    # targets
    def set_mode(self, name):
        if name == self.mode:
            return
        self.mode = name
        m = self.m = MODES[name]
        ctx, (w, h) = self.ctx, m['size']
        for t in self.targets:
            t.release()
        self.targets = []
        t0 = math.tan(math.radians(m['vfov']) / 2)
        self.tan = (t0 * w / h, t0)
        r2 = self.tan[0] ** 2 + self.tan[1] ** 2
        reach = 1.0 + m['k1'] * r2 + m['k2'] * r2 * r2     # how much further out the lens sees than a distortion-free one
        self.src_tan = (self.tan[0] * reach * 1.02, self.tan[1] * reach * 1.02)
        sw, sh = (int(round(v * min(reach, 1.3) / 16.0)) * 16 for v in (w, h))

        def target(size, components=4, dtype='f2', samples=0):
            if samples:
                tex = ctx.renderbuffer(size, components, samples=samples, dtype=dtype)
            else:
                tex = ctx.texture(size, components, dtype=dtype)
                tex.filter = (moderngl.LINEAR, moderngl.LINEAR)
                tex.repeat_x = tex.repeat_y = False
            fbo = ctx.framebuffer(color_attachments=[tex])
            self.targets += [fbo, tex]
            return fbo, tex
        self.f_draw, _ = target((sw, sh), samples=0 if self.light else 2)
        self.f_scene, self.t_scene = target((sw, sh))
        self.f_g1a, self.t_g1a = target((sw // 4, sh // 4))
        self.f_g1b, self.t_g1b = target((sw // 4, sh // 4))
        self.f_g2a, self.t_g2a = target((sw // 16, sh // 16))
        self.f_g2b, self.t_g2b = target((sw // 16, sh // 16))
        self.f_cam, self.t_cam = target((w, h), dtype='f1')
        self.f_link, self.t_link = target((w, h), dtype='f1')
        self.f_pack, _ = target((w, h * 3 // 2), components=1, dtype='f1')
        self.packed = np.zeros((h * 3 // 2, w), np.uint8)
        self.last = self.t_cam

    def loading(self):
        return self.img.loading() + self.dem.loading()

    def take_tiles(self, budget=0.006):
        """Puts tiles the workers have fetched on the card, for a few milliseconds at most."""
        end = time.perf_counter() + budget
        done = self.store.done
        while done and time.perf_counter() < end:
            key, data = done.popleft()
            (self.img if key[0] == 'img' else self.dem).receive(key, data)
        self.img.finish()

    def render(self, view, dt, weak=0.0, wind=(0.0, 0.0)):
        """Draws the picture from view (lat, lon, alt: degrees and metres above sea level; roll, pitch, yaw: radians;
        shake: 0..1) and returns it as YUV 4:2:0, H * 3 / 2 rows of W bytes. weak: how bad the analog signal is, 0..1.
        wind: metres a second the air moves east and north."""
        ctx, m, (w, h) = self.ctx, self.m, self.m['size']
        self.clock += dt
        mx, my = mercator(view['lat'], view['lon'])
        metres = EARTH_C * math.cos(math.radians(view['lat']))       # to one Mercator unit, here
        # the pictures reach furthest the way the camera faces (pointing straight down, it faces nowhere)
        axes = camera_axes(view['roll'], view['pitch'], view['yaw'])
        ahead = (-axes[2][0] * IMG_AHEAD, axes[2][1] * IMG_AHEAD)
        img_lv = self.img.update(mx, my, ahead)
        dem_lv = self.dem.update(mx, my)
        self.take_tiles()
        ground = self.dem.height(mx, my)
        if ground is not None:
            self.ground = ground
        alt = max(view['alt'], self.ground + CAMERA_HEIGHT)
        if self.anchor is None or abs(mx - self.anchor[0]) * metres > 200000 or abs(my - self.anchor[1]) * metres > 200000:
            self.anchor = (mx, my)
        cam = ((mx - self.anchor[0]) * metres, (self.anchor[1] - my) * metres, alt)
        self.drift += np.array(wind) * dt
        azimuth = math.radians(150.0 if view['lat'] >= 0 else 30.0)      # mid-morning, as in most of the imagery
        elevation = math.radians(SUN_ELEVATION)
        sun = np.array((math.sin(azimuth) * math.cos(elevation), math.cos(azimuth) * math.cos(elevation),
                        math.sin(elevation)))
        above = alt - self.ground
        base = self.ground + CLOUD_BASE
        cover = CLOUD_COVER * min(1.0, max(0.0, (CLOUD_BASE - 300.0 - above) / 500.0))     # clear sky near the layer
        common = dict(u_sun=tuple(sun), u_cam=cam, u_cloud=(base, cover, -self.drift[0], -self.drift[1]), u_noise=0)
        self.noise.use(0)

        tx, ty = self.src_tan
        near, far = 0.05, 400000.0
        proj = np.array(((1 / tx, 0, 0, 0), (0, 1 / ty, 0, 0),
                         (0, 0, (far + near) / (near - far), 2 * far * near / (near - far)), (0, 0, -1, 0)))
        view4 = np.eye(4)
        view4[:3, :3] = axes

        # The scene: sky first, then the ground from the horizon inwards, so that nearer ground covers further
        # (seen from the middle of the rings that order is exact, and needs no depth buffer).
        self.f_draw.use()
        ctx.enable_only(moderngl.CULL_FACE)
        put(self.progs['sky'], u_right=tuple(axes[0] * tx), u_up=tuple(axes[1] * ty), u_fwd=tuple(-axes[2]), **common)
        self.vaos['sky'].render(moderngl.TRIANGLES)
        for unit, tex in enumerate((self.dem.tex, self.img.tex, self.img.chroma, self.img.have), 1):
            tex.use(unit)
        put(self.progs['ground'], u_view_proj=(proj @ view4).T.copy(), u_inv_s=1.0 / metres,
            u_dem_texel=metres / (1 << DEM_ZMAX) / TILE, u_ground=self.ground, u_dem=1, u_dem_lv=dem_lv,
            u_luma=2, u_chroma=3, u_have=4, u_img_lv=img_lv, u_reach=ahead + (IMG_REACH,), u_sharp=0.0, **common)
        limit = min(RING_LAST, max(30000.0, 3570.0 * math.sqrt(max(above, 1.0)) * 1.3 + 20000.0))
        skip = (self.rings - 1) - int(np.searchsorted(self.radii[:-1], limit))
        first, ground = skip * self.segments * 6, self.vaos['ground']
        ground.render(moderngl.TRIANGLES, vertices=ground.vertices - first, first=first)      # to the end, not past it
        ctx.copy_framebuffer(self.f_scene, self.f_draw)

        # Glow: what overflows the sensor, blurred at two sizes.
        ctx.disable(moderngl.CULL_FACE)
        self._pass('bright', self.f_g1a, self.t_scene, u_px=(1.0 / self.t_scene.width, 1.0 / self.t_scene.height),
                   u_exposure=self.exposure, u_knee=1.0)
        self._pass('blur', self.f_g1b, self.t_g1a, u_step=(1.0 / self.t_g1a.width, 0.0))
        self._pass('blur', self.f_g1a, self.t_g1b, u_step=(0.0, 1.0 / self.t_g1a.height))
        self._pass('shrink', self.f_g2a, self.t_g1a, u_px=(1.0 / self.t_g1a.width, 1.0 / self.t_g1a.height))
        self._pass('blur', self.f_g2b, self.t_g2a, u_step=(1.0 / self.t_g2a.width, 0.0))
        self._pass('blur', self.f_g2a, self.t_g2b, u_step=(0.0, 1.0 / self.t_g2a.height))

        # The camera. Where the sun is in its picture: the lens bends it inwards from where a pinhole would put it.
        s = axes @ sun
        front = s[2] < -0.05
        su = (s[0] / -s[2], s[1] / -s[2]) if front else (9.0, 9.0)
        ru = math.hypot(*su)
        rd = ru
        k1, k2 = m['k1'], m['k2']
        for _ in range(12):
            rd -= (rd * (1 + k1 * rd * rd + k2 * rd ** 4) - ru) / (1 + 3 * k1 * rd * rd + 5 * k2 * rd ** 4)
        sq = (su[0] * rd / ru, su[1] * rd / ru)
        turn = np.zeros(3)
        if self.last_axes is not None and dt > 0:        # how the camera turned since the last picture, in its own axes
            rel = axes @ self.last_axes.T
            turn = 0.5 * np.array((rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1])) * m['readout'] / dt
        self.last_axes = axes
        self.t_g1a.use(1)
        self.t_g2a.use(2)
        self._pass('camera', self.f_cam, self.t_scene, u_scene=0, u_glow1=1, u_glow2=2, u_noise=3,
                   u_sun_uv=(su[0] / tx * 0.5 + 0.5, su[1] / ty * 0.5 + 0.5, 1.0 if front else 0.0),
                   u_tan=self.tan, u_src_tan=self.src_tan, u_lens=(m['k1'], m['k2'], m['fringe']),
                   u_turn=tuple(np.clip(turn, -0.2, 0.2)),
                   u_shake=(0.0007 * view.get('shake', 0.0), 2.3, float(self.rng.random())),
                   u_exposure=self.exposure, u_sun_q=sq,
                   u_look=(m['saturation'], m['grain'], m['smear'], m['vignette']),
                   u_seed=(float(self.rng.integers(0, 4096)), float(self.rng.integers(0, 4096))), noise_unit=3)
        last = self.t_cam
        if m['analog']:
            self._roll(weak, dt)
            self._pass('analog', self.f_link, self.t_cam, u_size=(float(w), float(h)), u_weak=weak, u_roll=self.roll,
                       u_time=self.clock, u_rand=tuple(float(v) for v in self.rng.random(4)))
            last = self.t_link
        self.last = last
        hd = h >= 720
        self._pass('pack', self.f_pack, last, u_size=(float(w), float(h)),
                   u_k=(0.2126, 0.7152, 0.0722) if hd else (0.299, 0.587, 0.114))
        self.f_pack.read_into(self.packed, components=1)

        # Auto-exposure, as a camera does it: from the picture it has just made, metered on the middle and lower part.
        seen = (float(self.packed[h * 3 // 10:h * 9 // 10:8, w // 6:w * 5 // 6:8].mean()) - 16.0) / 219.0
        self.exposure = min(8.0, max(0.08, self.exposure * (0.44 / max(seen, 0.03)) ** min(1.0, dt / 0.4)))
        return self.packed

    def _pass(self, name, fbo, source, noise_unit=None, **uniforms):
        fbo.use()
        source.use(0)
        if noise_unit is not None:
            self.noise.use(noise_unit)
        put(self.progs[name], u_tex=0, **uniforms)
        self.vaos[name].render(moderngl.TRIANGLES)

    def _roll(self, weak, dt):
        """Vertical hold: a signal this weak now and then lets the picture roll for a moment."""
        if self.rolling > 0:
            self.rolling -= dt
            self.roll = (self.roll + self.roll_speed * dt) % 1.0
            if self.rolling <= 0:
                self.roll = 0.0
        elif weak > 0.6 and self.rng.random() < (weak - 0.6) * 1.2 * dt:
            self.rolling = float(self.rng.uniform(0.3, 1.5))
            self.roll_speed = float(self.rng.choice((-1, 1)) * self.rng.uniform(0.4, 2.5))

    def picture(self):
        """The last picture as a PIL image (for stills and tests)."""
        return Image.frombytes('RGBA', self.m['size'], self.last.read()).transpose(Image.FLIP_TOP_BOTTOM).convert('RGB')

    def small(self, width):
        """The last picture scaled down to about this width: (width, height, RGB bytes from the top row down)."""
        w, h = self.m['size']
        width = max(64, min(int(width), w))
        size = (width, max(2, round(width * h / w)))
        if self.small_target is None or self.small_target[0].size != size:
            for t in self.small_target or ():
                t.release()
            tex = self.ctx.texture(size, 3)
            self.small_target = (self.ctx.framebuffer(color_attachments=[tex]), tex)
        self.last.build_mipmaps()             # so that shrinking it averages instead of skipping pixels
        self.last.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
        self._pass('copy', self.small_target[0], self.last)
        self.last.filter = (moderngl.LINEAR, moderngl.LINEAR)
        return size + (self.small_target[0].read(components=3),)

    def release(self):
        for t in self.targets + list(self.small_target or ()):
            t.release()
        self.img.release()
        self.dem.release()
        self.noise.release()


# --------------------------------------------------------------------------------------------- encoder


class Encoder:
    """H.264 (libx264, tuned for no delay): a picture in, its NAL units out."""

    def __init__(self, mode, fps=FPS):
        m = MODES[mode]
        w, h = m['size']
        # More pictures a second differ less from one to the next: the bit rate grows with the root of the rate.
        self.mode, self.fps, self.bitrate = mode, fps, int(m['bitrate'] * (fps / 30.0) ** 0.5)
        kbps = self.bitrate // 1000
        colour = 'bt709' if h >= 720 else 'smpte170m'
        cc = self.cc = av.CodecContext.create('libx264', 'w')
        cc.width, cc.height, cc.pix_fmt = w, h, 'yuv420p'
        cc.time_base, cc.framerate = fractions.Fraction(1, fps), fractions.Fraction(fps, 1)
        cc.bit_rate = self.bitrate
        # A key frame every second, so a player that joins or loses packets has a picture again at once. 'superfast'
        # looks the same as the slower presets at these bit rates and takes a third less processor time.
        cc.options = {'preset': 'superfast', 'tune': 'zerolatency', 'profile': 'main',
                      'forced-idr': '1',
                      'x264-params': 'keyint=%d:min-keyint=%d:scenecut=0:vbv-maxrate=%d:vbv-bufsize=%d:'
                                     'colorprim=%s:transfer=%s:colormatrix=%s'
                                     % (fps, fps, kbps, kbps // 2, colour, colour, colour)}
        cc.open()
        self.count = 0
        self.sps = self.pps = None

    def encode(self, yuv, key=False):
        """(NAL units, whether it is a key frame) of one picture: H * 3 / 2 rows of W bytes, YUV 4:2:0."""
        frame = av.VideoFrame.from_ndarray(yuv, format='yuv420p')
        frame.pts = self.count
        self.count += 1
        if key:
            frame.pict_type = av.video.frame.PictureType.I
        nals, is_key = [], False
        for packet in self.cc.encode(frame):
            is_key = is_key or packet.is_keyframe
            for nal in re.split(b'\x00\x00\x01', bytes(packet)):
                nal = nal.rstrip(b'\x00')         # the zeros before the next start code
                if not nal:
                    continue
                kind = nal[0] & 31
                if kind == 7:
                    self.sps = nal
                elif kind == 8:
                    self.pps = nal
                nals.append(nal)
        return nals, is_key

    def close(self):
        self.cc = None

# --------------------------------------------------------------------------------------------- RTSP


class Client:
    """One player connected to the RTSP server."""

    def __init__(self, sock, addr):
        self.sock, self.addr = sock, addr
        self.session = '%016X' % int.from_bytes(os.urandom(8), 'big')
        self.transport = None          # 'udp' or 'tcp', once SETUP has chosen
        self.rtp_to = self.rtcp_to = None
        self.channels = (0, 1)
        self.playing = self.started = False
        self.seen = time.time()
        self.out = queue.Queue(maxsize=180)        # pictures waiting to go out: 3 seconds at the highest rate
        self.write_lock = threading.Lock()
        self.closed = False

    def close(self):
        self.closed = True
        self.playing = False
        try:
            self.out.put_nowait(None)
        except queue.Full:
            pass
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()


class RtspServer:
    """A small RTSP 1.0 server (RFC 2326) for one live H.264 stream (RFC 6184), over UDP or interleaved in
    the RTSP connection, to any number of players. Any path is answered with the stream."""
    PACKET = 1400       # bytes of RTP payload: fits an Ethernet frame
    TIMEOUT = 60

    def __init__(self, port, host=''):
        self.listener = socket.create_server((host, port))
        self.port = port
        self.rtp, self.rtcp = self._udp_pair(host)
        self.ssrc = int.from_bytes(os.urandom(4), 'big')
        self.seq = int.from_bytes(os.urandom(2), 'big')
        self.stamp = 0
        self.sent_packets = self.sent_bytes = 0
        self.reported = 0.0
        self.lock = threading.Lock()
        self.clients = []
        self.sps = self.pps = None
        self.bitrate, self.fps = 0, FPS
        self.live = False              # there is a stream to play: not before its first picture, nor after end()
        self.want_key = False
        self.closed = False
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._listen, daemon=True).start()

    @staticmethod
    def _udp_pair(host):
        """RTP goes from an even port and RTCP from the next."""
        for port in range(6970, 7400, 2):
            a, b = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                a.bind((host, port))
                b.bind((host, port + 1))
                a.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 21)
                return a, b
            except OSError:
                a.close()
                b.close()
        raise OSError('no free UDP ports for the video')

    def close(self):
        self.closed = True
        for s in (self.listener, self.rtp, self.rtcp):
            s.close()
        with self.lock:
            clients, self.clients = self.clients, []
        for c in clients:
            c.close()

    def watching(self):
        with self.lock:
            return sum(1 for c in self.clients if c.playing)

    def set_stream(self, sps, pps, bitrate, fps):
        """What the stream is, for the players that ask. From here on there is one."""
        self.sps, self.pps, self.bitrate, self.fps = sps, pps, bitrate, fps
        self.live = True

    def end(self):
        """The stream is over, as when a camera loses power: its players are told and hung up on, and a player
        that asks for it is turned away, until set_stream starts another."""
        self.live = False
        with self.lock:
            clients, self.clients = self.clients, []
        bye = self._report(time.time()) + struct.pack('>BBHI', 0x81, 203, 1, self.ssrc)
        for c in clients:
            if c.playing and c.transport == 'udp':        # over TCP the closed connection says it
                try:
                    self.rtcp.sendto(bye, c.rtcp_to)
                except OSError:
                    pass
            c.close()

    def _report(self, now):
        """An RTCP sender report: ties the stream's clock to the time of day."""
        ntp = now + 2208988800
        return struct.pack('>BBHIIIIII', 0x80, 200, 6, self.ssrc, int(ntp), int(ntp % 1 * (1 << 32)), self.stamp,
                           self.sent_packets & 0xFFFFFFFF, self.sent_bytes & 0xFFFFFFFF)

    # sending
    def send(self, nals, key, when):
        """One picture to every player. when: seconds on a steady clock."""
        stamp = self.stamp = int(when * 90000) & 0xFFFFFFFF
        packets = []
        for n, nal in enumerate(nals):
            last = n == len(nals) - 1
            if len(nal) <= self.PACKET:
                packets.append(self._rtp(last, stamp) + nal)
                continue
            # too long for one packet: FU-A fragments, each led by the unit's type and start / end marks
            head, kind = (nal[0] & 0xE0) | 28, nal[0] & 31
            for at in range(1, len(nal), self.PACKET):
                end = at + self.PACKET >= len(nal)
                marks = (0x80 if at == 1 else 0) | (0x40 if end else 0)
                packets.append(self._rtp(last and end, stamp) + bytes((head, kind | marks)) + nal[at:at + self.PACKET])
        self.sent_packets += len(packets)
        self.sent_bytes += sum(len(p) - 12 for p in packets)
        report = None
        now = time.time()
        if now - self.reported > 3:
            self.reported = now
            report = self._report(now)
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            if not c.playing or c.closed:
                continue
            if not c.started:
                if not key:               # a player can only begin at a key frame
                    self.want_key = True
                    continue
                c.started = True
            if c.transport == 'udp' and now - c.seen > self.TIMEOUT + 15:      # it went away without saying so
                self._drop(c)
                continue
            try:
                c.out.put_nowait((packets, report))
            except queue.Full:            # it doesn't take the stream as fast as it comes
                self._drop(c)

    def _rtp(self, marker, stamp):
        self.seq = (self.seq + 1) & 0xFFFF
        return struct.pack('>BBHII', 0x80, 96 | (0x80 if marker else 0), self.seq, stamp, self.ssrc)

    def _write(self, c):
        """A player's own sender, so that a slow one holds up nobody else."""
        while True:
            item = c.out.get()
            if item is None or c.closed:
                return
            packets, report = item
            try:
                if c.transport == 'udp':
                    for n, p in enumerate(packets):
                        self.rtp.sendto(p, c.rtp_to)
                        if n % 24 == 23:          # not all at once: a big key frame would overflow the player's socket
                            time.sleep(0.001)
                    if report:
                        self.rtcp.sendto(report, c.rtcp_to)
                else:
                    a, b = c.channels
                    data = b''.join(b'$' + bytes((a,)) + struct.pack('>H', len(p)) + p for p in packets)
                    if report:
                        data += b'$' + bytes((b,)) + struct.pack('>H', len(report)) + report
                    with c.write_lock:
                        c.sock.sendall(data)
            except OSError:
                self._drop(c)
                return

    def _drop(self, c):
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
        c.close()

    # receiving
    def _listen(self):
        """Players' receiver reports (and the packets they send to open a firewall): a sign that they are still there."""
        while not self.closed:
            try:
                _, addr = self.rtcp.recvfrom(2048)
            except ConnectionResetError:      # Windows: an earlier packet of ours found no one listening
                continue
            except OSError:
                return
            with self.lock:
                for c in self.clients:
                    if c.rtcp_to == addr:
                        c.seen = time.time()

    def _accept(self):
        while not self.closed:
            try:
                sock, addr = self.listener.accept()
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.TIMEOUT * 3)
            c = Client(sock, addr)
            with self.lock:
                self.clients.append(c)
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()
            threading.Thread(target=self._write, args=(c,), daemon=True).start()

    def _serve(self, c):
        buf = b''
        try:
            while not c.closed:
                if buf[:1] == b'$':                  # interleaved data from the player (its RTCP): skipped
                    if len(buf) >= 4 and len(buf) >= 4 + struct.unpack('>H', buf[2:4])[0]:
                        buf = buf[4 + struct.unpack('>H', buf[2:4])[0]:]
                        c.seen = time.time()
                        continue
                else:
                    end = buf.find(b'\r\n\r\n')
                    if end >= 0:
                        lines = buf[:end].decode('latin-1').lstrip().split('\r\n')
                        headers = {k.strip().lower(): v.strip() for k, _, v in (line.partition(':') for line in lines[1:])}
                        size = int(headers.get('content-length') or 0)
                        if len(buf) >= end + 4 + size:
                            buf = buf[end + 4 + size:]
                            c.seen = time.time()
                            if not self._request(c, lines[0], headers):
                                break
                            continue
                    elif len(buf) > 65536:
                        break
                data = c.sock.recv(65536)
                if not data:
                    break
                buf += data
        except (OSError, ValueError):
            pass
        self._drop(c)

    def _request(self, c, line, headers):
        """Answers one request. False to hang up."""
        parts = line.split()
        if len(parts) != 3 or not parts[2].startswith('RTSP/'):
            return False
        method, url = parts[0].upper(), parts[1]
        base = re.sub(r'/trackID=\d+$', '', url).rstrip('/')

        def reply(status, text, extra=(), body=''):
            out = ['RTSP/1.0 %d %s' % (status, text), 'CSeq: %s' % headers.get('cseq', '0'), 'Server: ArduPilot SITL camera']
            out += extra
            if body:
                out.append('Content-Length: %d' % len(body))
            with c.write_lock:
                c.sock.sendall(('\r\n'.join(out) + '\r\n\r\n' + body).encode('latin-1'))
        session = 'Session: %s;timeout=%d' % (c.session, self.TIMEOUT)
        if method == 'OPTIONS':
            reply(200, 'OK', ['Public: OPTIONS, DESCRIBE, SETUP, PLAY, PAUSE, TEARDOWN, GET_PARAMETER, SET_PARAMETER'])
        elif method in ('DESCRIBE', 'SETUP', 'PLAY') and not self.live:      # no vehicle: nothing to play
            reply(503, 'Service Unavailable')
        elif method == 'DESCRIBE':
            sps, pps = self.sps, self.pps
            sdp = '\r\n'.join((
                'v=0', 'o=- %d 1 IN IP4 %s' % (self.ssrc, c.sock.getsockname()[0]), 's=ArduPilot SITL camera',
                'c=IN IP4 0.0.0.0', 't=0 0', 'a=tool:ardupilot-sitl', 'a=type:broadcast', 'a=control:*', 'a=range:npt=0-',
                'm=video 0 RTP/AVP 96', 'b=AS:%d' % (self.bitrate // 1000), 'a=rtpmap:96 H264/90000',
                'a=fmtp:96 packetization-mode=1;profile-level-id=%s;sprop-parameter-sets=%s,%s'
                % (sps[1:4].hex(), base64.b64encode(sps).decode(), base64.b64encode(pps).decode()),
                'a=framerate:%d' % self.fps, 'a=control:trackID=0', ''))
            reply(200, 'OK', ['Content-Base: %s/' % base, 'Content-Type: application/sdp'], sdp)
        elif method == 'SETUP':
            chosen = None
            for spec in headers.get('transport', '').split(','):
                fields = [f.strip() for f in spec.split(';')]
                opts = dict(f.split('=', 1) if '=' in f else (f, '') for f in fields[1:])
                pair = [int(v) for v in (opts.get('interleaved') or opts.get('client_port') or '').split('-') if v.isdigit()]
                if len(pair) == 1:
                    pair.append(pair[0] + 1)
                if fields[0].upper() == 'RTP/AVP/TCP':
                    c.transport, c.channels = 'tcp', tuple(pair or (0, 1))
                    chosen = 'RTP/AVP/TCP;unicast;interleaved=%d-%d' % c.channels
                elif (fields[0].upper() in ('RTP/AVP', 'RTP/AVP/UDP') and 'multicast' not in opts and len(pair) == 2
                      and 'client_port' in opts):
                    # only ever to the address the player connected from
                    c.transport, c.rtp_to, c.rtcp_to = 'udp', (c.addr[0], pair[0]), (c.addr[0], pair[1])
                    port = self.rtp.getsockname()[1]
                    chosen = 'RTP/AVP;unicast;client_port=%d-%d;server_port=%d-%d' % (pair[0], pair[1], port, port + 1)
                if chosen:
                    break
            if not chosen:
                reply(461, 'Unsupported Transport')
                return True
            reply(200, 'OK', ['Transport: %s;ssrc=%08X' % (chosen, self.ssrc), session])
        elif method == 'PLAY':
            if c.transport is None:
                reply(455, 'Method Not Valid in This State')
                return True
            reply(200, 'OK', [session, 'Range: npt=0.000-',
                              'RTP-Info: url=%s/trackID=0;seq=%d;rtptime=%d' % (base, (self.seq + 1) & 0xFFFF, self.stamp)])
            c.started = False
            c.playing = True
            self.want_key = True
        elif method == 'PAUSE':
            c.playing = False
            reply(200, 'OK', [session])
        elif method == 'TEARDOWN':
            reply(200, 'OK', [session])
            return False
        elif method in ('GET_PARAMETER', 'SET_PARAMETER'):
            reply(200, 'OK', [session])
        else:
            reply(501, 'Not Implemented')
        return True

# --------------------------------------------------------------------------------------------- the feed


class Track:
    """A vehicle's position and attitude as its telemetry brings them, played back a moment late: there is then
    always a later sample to move towards, and the picture glides instead of stepping from one to the next."""

    def __init__(self):
        self.lock = threading.Lock()
        self.reset()
        self.home = None            # (lat, lon)
        self.armed = False

    def reset(self):
        self.att = collections.deque(maxlen=160)      # (vehicle's clock in seconds, roll, pitch, yaw)
        self.pos = collections.deque(maxlen=160)      # (..., lat, lon, metres above sea level, metres above home)
        self.clock = collections.deque(maxlen=160)    # (vehicle's clock, ours when it arrived)

    def _stamp(self, boot_ms):
        t = boot_ms / 1000.0
        if self.clock and not -1.0 < t - self.clock[-1][0] < 30.0:      # it rebooted, or was replaced by another
            self.reset()
        self.clock.append((t, time.monotonic()))
        return t

    def attitude(self, boot_ms, roll, pitch, yaw):
        with self.lock:
            self.att.append((self._stamp(boot_ms), roll, pitch, yaw))

    def position(self, boot_ms, lat, lon, alt, above_home):
        with self.lock:
            self.pos.append((self._stamp(boot_ms), lat, lon, alt, above_home))

    def sample(self, now):
        """Where the vehicle was a moment before now (time.monotonic()), or None if it isn't known (yet)."""
        with self.lock:
            att, pos, clock = list(self.att), list(self.pos), list(self.clock)
        if len(att) < 2 or len(pos) < 2 or now - clock[-1][1] > 5.0:
            return None
        # The vehicle's clock against ours: a straight line through the last seconds (its slope is the speedup).
        t = np.array(clock)
        t0, l0 = t[:, 0].mean(), t[:, 1].mean()
        var = ((t[:, 0] - t0) ** 2).sum()
        rate = ((t[:, 0] - t0) * (t[:, 1] - l0)).sum() / var if var > 1e-6 else 1.0
        rate = min(max(rate, 0.005), 20.0)
        late = max(0.08, 1.5 * rate * max(att[-1][0] - att[-2][0], pos[-1][0] - pos[-2][0]))
        at = t0 + (now - late - l0) / rate
        out = {}
        for samples, names, angles in ((att, ('roll', 'pitch', 'yaw'), True),
                                       (pos, ('lat', 'lon', 'alt', 'above_home'), False)):
            k = len(samples) - 1
            while k > 1 and samples[k - 1][0] > at:
                k -= 1
            a, b = samples[k - 1], samples[k]
            f = min(max((at - a[0]) / (b[0] - a[0]), 0.0), 1.0) if b[0] > a[0] else 1.0
            for n, name in enumerate(names, 1):
                step = b[n] - a[n]
                if angles:
                    step = (step + math.pi) % (2 * math.pi) - math.pi      # the short way round
                out[name] = a[n] + step * f
        return out


class Feed(threading.Thread):
    """Renders, encodes and serves the camera's stream, for as long as its vehicle says where it is: without one
    there is no stream. Set mode, fps, noise, track, wind and rest from outside, at any time; read status and
    preview."""
    HOLD = 1.5          # seconds the last view stays when the telemetry stops, or the camera moves to another vehicle

    def __init__(self, cache_dir, port=8554, host=''):
        super().__init__(daemon=True)
        self.cache_dir, self.port, self.host = cache_dir, port, host
        self.mode = 'Digital 720p'
        self.fps = FPS                # pictures a second: one of RATES
        self.noise = 0.0              # the analog signal: 0 clean .. 100 lost
        self.track = None             # the vehicle the camera is on
        self.wind = (3.0, 1.0)        # metres a second east and north: moves the clouds
        self.rest = None              # (lat, lon, heading in degrees): where the next vehicle is expected (Home)
        self.want_preview = False
        self.preview_width = 320
        self.preview = None           # (width, height, RGB bytes) of a small copy of the last picture
        self.status = {'state': 'starting'}
        self.error = None
        self.running = True
        self.ready = threading.Event()        # set once the server listens, or it has failed
        self.grounds = {}

    def start(self):
        # macOS gives a thread half a megabyte of stack: too little for what OpenGL does in this one.
        was = threading.stack_size(16 << 20) if sys.platform == 'darwin' else None
        try:
            super().start()
        finally:
            if was is not None:
                threading.stack_size(was)

    def stop(self):
        self.running = False

    def run(self):
        server = store = None
        try:
            server = self.server = RtspServer(self.port, self.host)
            self.ready.set()
            ctx = moderngl.create_standalone_context()
            try:
                store = self.store = TileStore(self.cache_dir)
                renderer = Renderer(ctx, store)
                try:
                    self._loop(renderer, server)
                finally:
                    renderer.release()
            finally:
                ctx.release()
        except Exception as e:
            self.error = '%s: %s' % (type(e).__name__, e) if not isinstance(e, OSError) else str(e)
        finally:
            self.ready.set()
            self.status = {'state': 'stopped'}
            if store:
                store.stop()
            if server:
                server.close()

    def _loop(self, renderer, server):
        encoder = None
        last = start = time.monotonic()
        due = time.perf_counter()
        frames, rate_t, made, burst = 0, start, 0.0, 0.0
        shown = warmed = 0.0
        while self.running:
            now = time.monotonic()
            mode, fps = self.mode, self.fps
            if encoder is None or (mode, fps) != (encoder.mode, encoder.fps):
                renderer.set_mode(mode)
                encoder = Encoder(mode, fps)
                server.want_key = True
            view = self._view(now)
            if view is None:
                # No vehicle: no stream. The map at Home is kept loaded meanwhile (a picture now and then, sent to
                # no one), so the stream of the next vehicle starts with all of it there.
                if server.live:
                    server.end()
                self.preview = None
                if self.rest is not None and now - warmed >= 0.5:
                    warmed = now
                    renderer.render(self._rest(), 0.5, 0.0, self.wind)
                self.status = {'state': 'running', 'live': False, 'fps': 0.0, 'watching': 0,
                               'loading': renderer.loading(), 'online': self.store.online}
                last, due, frames, rate_t, made = now, time.perf_counter(), 0, now, 0.0
                end = time.perf_counter() + 0.1
                while renderer.store.done and time.perf_counter() < end - 0.01:
                    renderer.take_tiles(0.008)
                time.sleep(max(0.0, end - time.perf_counter()))
                continue
            m = MODES[renderer.mode]
            # A weak signal comes and goes: the slider sets how bad it is on average.
            burst += (np.random.random() - 0.5) * 0.9 * (now - last) ** 0.5 - (burst - 0.5) * 0.6 * (now - last)
            burst = min(max(burst, 0.0), 1.0)
            n = min(max(self.noise, 0.0), 100.0) / 100.0
            weak = n * (0.72 + 0.56 * burst) if m['analog'] else 0.0
            yuv = renderer.render(view, min(now - last, 0.5), weak, self.wind)
            last = now
            key, server.want_key = server.want_key, False
            nals, is_key = encoder.encode(yuv, key)
            if encoder.sps and encoder.pps:
                server.set_stream(encoder.sps, encoder.pps, encoder.bitrate, fps)
            watching = server.watching()
            if watching:
                server.send(nals, is_key, now)
            if self.want_preview and now - shown > 0.1:
                shown = now
                self.preview = renderer.small(self.preview_width)
            frames += 1
            if now - rate_t >= 1.0:
                made, frames, rate_t = frames / (now - rate_t), 0, now
            self.status = {'state': 'running', 'live': True, 'fps': made, 'watching': watching,
                           'loading': renderer.loading(), 'online': self.store.online, 'light': renderer.light,
                           'renderer': renderer.name}
            # Full rate while someone watches; a few pictures a second otherwise, which keeps the map loaded
            # and the stream ready to start at once.
            rate = fps if watching else min(fps, 10) if self.want_preview else 3
            due += 1.0 / rate
            wait = due - time.perf_counter()
            if wait < -0.25:
                due = time.perf_counter()
                if renderer.light:           # drawing holds up every other thread: leave the window its turn
                    time.sleep(0.03)
            while wait > 0.003 and renderer.store.done:       # use the pause for tiles that came in
                renderer.take_tiles(min(wait - 0.002, 0.008))
                wait = due - time.perf_counter()
            if wait > 0:
                time.sleep(wait)

    _held, _seen = None, -1e9

    def _view(self, now):
        """What the camera sees, or None without a vehicle that says where it is."""
        track = self.track
        s = track.sample(now) if track is not None else None
        if s is None:
            return self._held if track is not None and now - self._seen < self.HOLD else None
        # Height above home on top of the map's height at home: SITL's own altitude above sea level needn't match the map's.
        ground = self._ground(track.home)
        alt = s['alt'] if ground is None else ground + s['above_home'] + CAMERA_HEIGHT
        self._seen = now
        self._held = dict(lat=s['lat'], lon=s['lon'], alt=alt, roll=s['roll'], pitch=s['pitch'], yaw=s['yaw'],
                          shake=1.0 if track.armed else 0.0)
        return self._held

    def _rest(self):
        """The view from the ground at rest: Home, looking along its heading."""
        lat, lon, heading = self.rest
        return dict(lat=lat, lon=lon, alt=-1e9, roll=0.0, pitch=0.0, yaw=math.radians(heading), shake=0.0)

    def _ground(self, place):
        """The map's height at a place (lat, lon), or None while it is being fetched or isn't known."""
        if place is None:
            return None
        key = (round(place[0], 5), round(place[1], 5))
        if key not in self.grounds:
            self.grounds[key] = None

            def fetch():
                mx, my = mercator(*key)
                tx, ty = mx * (1 << DEM_ZMAX), my * (1 << DEM_ZMAX)
                for _ in range(5):
                    try:
                        tile = self.store.load(('dem', DEM_ZMAX, int(tx), int(ty)))
                    except Exception:
                        tile = None
                    if isinstance(tile, np.ndarray):
                        self.grounds[key] = tile_height(tile, tx % 1, ty % 1)
                        return
                    time.sleep(3)
                self.grounds.pop(key, None)        # try again later
            threading.Thread(target=fetch, daemon=True).start()
        return self.grounds.get(key)


def still(path, mode, lat, lon, alt, roll=0.0, pitch=0.0, yaw=0.0, weak=0.0, settle=8.0, cache=None):
    """Writes one picture to a file: python sitl_video.py out.png [mode] lat lon alt [roll pitch yaw (deg)] [weak]."""
    ctx = moderngl.create_standalone_context()
    store = TileStore(cache or os.path.join(os.path.dirname(os.path.abspath(__file__)), '.cache', 'tiles'))
    r = Renderer(ctx, store)
    r.set_mode(mode)
    view = dict(lat=lat, lon=lon, alt=alt, roll=math.radians(roll), pitch=math.radians(pitch), yaw=math.radians(yaw),
                shake=1.0)
    end = time.time() + settle
    frames = 0
    while True:
        r.render(view, 1.0 / FPS, weak, (4.0, 1.0))
        time.sleep(0.02)       # the workers need the interpreter too
        frames += 1
        if frames > 30 and (time.time() > end or (not r.loading() and not store.done)):
            break
    for _ in range(20):
        r.render(view, 1.0 / FPS, weak, (4.0, 1.0))
    r.picture().save(path)
    print('%s: %d frames, %d tiles still loading, ground %.0f m' % (path, frames, r.loading(), r.ground))
    store.stop()


if __name__ == '__main__':
    args = sys.argv[1:]
    if len(args) < 4:
        sys.exit(still.__doc__)
    name = next((n for n in MODES if n.lower().replace(' ', '') == args[1].lower().replace(' ', '')), None)
    still(args[0], name or 'Digital 720p', *(float(v) for v in args[(2 if name else 1):]))
