#!/usr/bin/env python3
"""Capture X11/XWayland application windows by title substring:  screenshot.py out_dir RViz Gazebo

Uses xwd on the window id (Qt/PIL screen grabs come back black under XWayland); decoding in
langrobot_formation.xwd_image."""
import ctypes
import re
import subprocess
import sys
import time

from langrobot_formation.xwd_image import parse_header, xwd_to_image


def set_mapped(wid, mapped):
    """Map / unmap a top-level window. Windows overlap on a small screen and xwd copies the screen area,
    so the other window is hidden while one is captured (raising was ignored by the window manager)."""
    x11 = ctypes.CDLL('libX11.so.6')
    x11.XOpenDisplay.restype = ctypes.c_void_p
    d = ctypes.c_void_p(x11.XOpenDisplay(None))
    (x11.XMapWindow if mapped else x11.XUnmapWindow)(d, ctypes.c_ulong(int(wid, 16)))
    x11.XFlush(d)
    time.sleep(1.5)


def capture(wid, path):
    d = subprocess.run(['xwd', '-silent', '-id', wid], capture_output=True, check=True).stdout
    img = xwd_to_image(d)
    img.save(path)
    return {'bits_per_pixel': parse_header(d)['bits_per_pixel'], 'size': img.size}


ALL = ('Gazebo', 'RViz')  # windows that overlap on the small screen: the others are hidden during a capture
tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout


def find(want):
    best = None
    for m in re.finditer(r'(0x[0-9a-f]+) "([^"]*)".*?(\d+)x(\d+)\+', tree):
        wid, title, w, h = m[1], m[2], int(m[3]), int(m[4])
        if want.lower() in title.lower() and w >= 200 and (best is None or w * h > best[1] * best[2]):
            best = (wid, w, h, title)
    return best


found = {k: find(k) for k in ALL}
for want in sys.argv[2:]:
    best = found.get(want)
    if best is None:
        print(f'{want}: window not found')
        continue
    path = f'{sys.argv[1]}/{want.lower()}.png'
    others = [b[0] for k, b in found.items() if k != want and b is not None]
    try:
        for o in others:
            set_mapped(o, False)
        info = capture(best[0], path)
        print(f'{want}: "{best[3]}" {best[1]}x{best[2]} {info} -> {path}')
    except Exception as ex:  # noqa: BLE001
        print(f'{want}: capture failed: {ex!r}')
    finally:
        for o in others:
            set_mapped(o, True)
