#!/usr/bin/env python3
"""Capture X11/XWayland application windows by title substring:  screenshot.py out_dir RViz Gazebo

Uses xwd on the window id (Qt/PIL screen grabs come back black under XWayland)."""
import ctypes
import re
import struct
import subprocess
import sys
import time

from PIL import Image


def set_mapped(wid, mapped):
    """Map / unmap a top-level window. Windows overlap on a small screen and xwd copies the screen area, so the
    other window is hidden while one is captured (raising was ignored by the window manager)."""
    x11 = ctypes.CDLL('libX11.so.6')
    x11.XOpenDisplay.restype = ctypes.c_void_p
    d = ctypes.c_void_p(x11.XOpenDisplay(None))
    (x11.XMapWindow if mapped else x11.XUnmapWindow)(d, ctypes.c_ulong(int(wid, 16)))
    x11.XFlush(d)
    time.sleep(1.5)


def capture(wid, path):
    d = subprocess.run(['xwd', '-silent', '-id', wid], capture_output=True, check=True).stdout
    h = struct.unpack('>25I', d[:100])
    header, width, height, bpl, ncolors = h[0], h[4], h[5], h[12], h[19]
    off = header + ncolors * 12
    Image.frombytes('RGBX', (width, height), d[off:off + bpl * height], 'raw', 'BGRX', bpl, 1).convert('RGB').save(path)


tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout
found = {}
for want in sys.argv[2:]:
    best = None
    for m in re.finditer(r'(0x[0-9a-f]+) "([^"]*)".*?(\d+)x(\d+)\+', tree):
        wid, title, w, h = m[1], m[2], int(m[3]), int(m[4])
        if want.lower() in title.lower() and w >= 200 and (best is None or w * h > best[1] * best[2]):
            best = (wid, w, h, title)
    if best is None:
        print(f'{want}: window not found')
    else:
        found[want] = best
for want, best in found.items():
    path = f'{sys.argv[1]}/{want.lower()}.png'
    others = [b[0] for k, b in found.items() if k != want]
    try:
        for o in others:
            set_mapped(o, False)
        capture(best[0], path)
        print(f'{want}: "{best[3]}" {best[1]}x{best[2]} -> {path}')
    except Exception as ex:  # noqa: BLE001
        print(f'{want}: capture failed: {ex!r}')
    finally:
        for o in others:
            set_mapped(o, True)
