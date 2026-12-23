#!/usr/bin/env python3
"""Record the whole screen (Gazebo + RViz2 windows) for the LangRobot demo video.

Uses GNOME Shell's built-in screencast (works on Ubuntu 22.04 GNOME/Wayland, no extra
packages). GNOME stops a screencast when the requesting process disconnects, so this script
stays running until Ctrl+C (or SIGTERM), then stops the recording cleanly.

  ros2 run langrobot_bringup record_demo.py                 # ~/Videos/LangRobot_demo/<time>.webm
  ros2 run langrobot_bringup record_demo.py --name seed3_run1 --fps 30
"""
import argparse
import os
import signal
import time

from gi.repository import Gio, GLib


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/Videos/LangRobot_demo'))
    ap.add_argument('--name', default=time.strftime('langrobot_demo_%Y%m%d_%H%M%S'))
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--duration', type=float, default=0.0, help='seconds (0 = until Ctrl+C)')
    a = ap.parse_args()
    os.makedirs(a.dir, exist_ok=True)
    path = os.path.join(a.dir, a.name + '.webm')
    bus = Gio.bus_get_sync(Gio.BusType.SESSION, None)
    proxy = Gio.DBusProxy.new_sync(bus, Gio.DBusProxyFlags.NONE, None, 'org.gnome.Shell.Screencast',
                                   '/org/gnome/Shell/Screencast', 'org.gnome.Shell.Screencast', None)
    opts = {'framerate': GLib.Variant('i', a.fps), 'draw-cursor': GLib.Variant('b', True)}
    ok, filename = proxy.call_sync('Screencast', GLib.Variant('(sa{sv})', (path, opts)),
                                   Gio.DBusCallFlags.NONE, -1, None).unpack()
    if not ok:
        raise SystemExit('GNOME refused to start the screencast')
    print(f'RECORDING -> {filename}  (Ctrl+C to stop)', flush=True)
    loop = GLib.MainLoop()

    def stop(*_):
        proxy.call_sync('StopScreencast', None, Gio.DBusCallFlags.NONE, -1, None)
        print(f'STOPPED  -> {filename}', flush=True)
        loop.quit()
    GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGINT, stop)
    GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGTERM, stop)
    if a.duration > 0:
        GLib.timeout_add(int(a.duration * 1000), stop)
    loop.run()


if __name__ == '__main__':
    main()
