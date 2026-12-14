#!/usr/bin/env python3
"""Draws the app icon: assets/icon.png (512 px) and assets/icon.ico (16-256 px). Needs Pillow.

    python assets/make_icon.py
"""
import math
import os

from PIL import Image, ImageChops, ImageDraw, ImageFilter

S = 2048                      # drawing size; scaled down at the end for smooth edges
HERE = os.path.dirname(os.path.abspath(__file__))


def lerp(a, b, t):
    return tuple(round(x + (y - x) * t) for x, y in zip(a, b))


def background():
    """Rounded dark tile with a soft blue glow behind where the plane flies."""
    n = 128                    # the gradient is smooth: draw it small and scale it up
    bg = Image.new('RGB', (n, n))
    px = bg.load()
    for y in range(n):
        for x in range(n):
            d = math.hypot(x / n - 0.62, y / n - 0.36)
            px[x, y] = lerp((30, 52, 92), (9, 12, 19), min(1.0, d * 1.35))
    bg = bg.resize((S, S), Image.BICUBIC).filter(ImageFilter.GaussianBlur(S / 200))
    mask = Image.new('L', (S, S), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, S - 1, S - 1), radius=int(S * 0.22), fill=255)
    tile = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    tile.paste(bg, (0, 0), mask)
    return tile, mask


def rings(mask):
    """Faint radar range rings and cross hairs around the plane."""
    layer = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    cx, cy = 0.62 * S, 0.38 * S
    for k, r in enumerate((0.16, 0.31, 0.46, 0.61)):
        a = 70 - 12 * k
        d.ellipse((cx - r * S, cy - r * S, cx + r * S, cy + r * S), outline=(125, 211, 252, a), width=int(S * 0.006))
    w = int(S * 0.004)
    d.line((cx, 0, cx, S), fill=(125, 211, 252, 34), width=w)
    d.line((0, cy, S, cy), fill=(125, 211, 252, 34), width=w)
    return Image.composite(layer, Image.new('RGBA', (S, S), (0, 0, 0, 0)), mask)


def bezier(p0, p1, p2, p3, n=400):
    for i in range(n + 1):
        t = i / n
        u = 1 - t
        yield (u ** 3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t ** 3 * p3[0],
               u ** 3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t ** 3 * p3[1])


def trail(end, heading_deg):
    """Flight trail curving in from the bottom left and meeting the plane along its heading, plus its glow."""
    a = math.radians(heading_deg)
    approach = (end[0] - math.sin(a) * 0.30 * S, end[1] + math.cos(a) * 0.30 * S)
    pts = list(bezier((0.30 * S, 1.02 * S), (0.02 * S, 0.80 * S), approach, end))
    line = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(line)
    for i in range(len(pts) - 1):
        t = i / (len(pts) - 1)
        col = lerp((45, 212, 191), (77, 163, 255), t)
        w = int(S * (0.012 + 0.030 * t))
        d.line((pts[i], pts[i + 1]), fill=col + (round(40 + 215 * t),), width=w)
        d.ellipse((pts[i][0] - w / 2, pts[i][1] - w / 2, pts[i][0] + w / 2, pts[i][1] + w / 2), fill=col + (round(40 + 215 * t),))
    glow = line.filter(ImageFilter.GaussianBlur(S * 0.03))
    return line, glow


def plane(center, heading_deg, length):
    """Top view of a fixed-wing aircraft, nose along heading (0 = north, clockwise)."""
    half = [(0, -50), (3, -47.5), (4.6, -42), (5.2, -14), (47, 7), (47, 14), (5.2, 5), (4.2, 33),
            (17.5, 43), (17.5, 49), (3, 46), (0, 49)]
    shape = half + [(-x, y) for x, y in reversed(half[1:-1])]
    a = math.radians(heading_deg)
    k = length / 100
    out = []
    for x, y in shape:
        x, y = x * k, y * k
        out.append((center[0] + x * math.cos(a) - y * math.sin(a), center[1] + x * math.sin(a) + y * math.cos(a)))
    return out


def main():
    tile, mask = background()
    img = Image.alpha_composite(tile, rings(mask))

    heading = 45
    center = (0.60 * S, 0.40 * S)
    length = 0.50 * S
    # The trail ends at the plane's tail.
    tail = (center[0] - math.sin(math.radians(heading)) * length * 0.42,
            center[1] + math.cos(math.radians(heading)) * length * 0.42)
    line, glow = trail(tail, heading)
    img = Image.alpha_composite(img, glow)
    img = Image.alpha_composite(img, line)

    poly = plane(center, heading, length)
    halo = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    ImageDraw.Draw(halo).polygon(poly, fill=(77, 163, 255, 255))
    img = Image.alpha_composite(img, halo.filter(ImageFilter.GaussianBlur(S * 0.035)))
    shadow = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    ImageDraw.Draw(shadow).polygon([(x + S * 0.012, y + S * 0.018) for x, y in poly], fill=(0, 0, 0, 150))
    img = Image.alpha_composite(img, shadow.filter(ImageFilter.GaussianBlur(S * 0.01)))
    body = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    ImageDraw.Draw(body).polygon(poly, fill=(245, 250, 255, 255))
    img = Image.alpha_composite(img, body)

    # Keep everything inside the rounded tile.
    img.putalpha(ImageChops.multiply(img.getchannel('A'), mask))
    big = img.resize((512, 512), Image.LANCZOS)
    big.save(os.path.join(HERE, 'icon.png'), optimize=True)
    big.save(os.path.join(HERE, 'icon.ico'), sizes=[(n, n) for n in (16, 20, 24, 32, 40, 48, 64, 128, 256)])
    print('wrote assets/icon.png and assets/icon.ico')


if __name__ == '__main__':
    main()
