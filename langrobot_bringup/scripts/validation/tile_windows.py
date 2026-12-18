#!/usr/bin/env python3
"""Put the Gazebo GUI and RViz windows side by side, on top, on the X display (XWayland). Uses libX11 via ctypes
(no wmctrl/xdotool on this machine).  Evidence tooling for the B1 recordings: the desktop capture must show them.

    tile_windows.py            # waits up to 180 s for both windows, then tiles once
"""
import ctypes
import ctypes.util
import re
import subprocess
import sys
import time

x11 = ctypes.CDLL(ctypes.util.find_library('X11'))
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
x11.XMoveResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int,
                                  ctypes.c_uint, ctypes.c_uint]
x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XFlush.argtypes = [ctypes.c_void_p]


class _CM(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong), ('send_event', ctypes.c_int),
                ('display', ctypes.c_void_p), ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong),
                ('format', ctypes.c_int), ('data', ctypes.c_long * 5)]


def find(title_re: str, cls: str) -> int | None:
    out = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout
    for line in out.splitlines():
        m = re.match(r'\s+(0x[0-9a-f]+) "(.*)": \("(.*?)" "(.*?)"\)\s+(\d+)x(\d+)', line)
        if m and re.search(title_re, m.group(2)) and cls in m.group(3) + m.group(4) and int(m.group(5)) > 100:
            return int(m.group(1), 16)
    return None


def main() -> int:
    dpy = x11.XOpenDisplay(None)
    if not dpy:
        sys.exit('no X display')
    gz = rv = None
    for _ in range(180):
        gz, rv = find(r'^Gazebo$', 'ign-gazebo-gui'), find(r'RViz', 'rviz2')
        if gz and rv:
            break
        time.sleep(1)
    if not (gz and rv):
        sys.exit(f'windows not found: gazebo={gz} rviz={rv}')
    # 1366x768 screen. The Gazebo GUI cannot be narrower than about 1296 px, so side by side is impossible:
    # Gazebo keeps its place (3D view on its left) and RViz is raised over Gazebo's right-hand entity-tree panel.
    for w, x, wd in ((gz, 70, 1296), (rv, 760, 606)):
        x11.XMoveResizeWindow(dpy, w, x, 40, wd, 700)
        x11.XRaiseWindow(dpy, w)
    x11.XFlush(dpy)
    print(f'tiled gazebo=0x{gz:x} rviz=0x{rv:x}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
