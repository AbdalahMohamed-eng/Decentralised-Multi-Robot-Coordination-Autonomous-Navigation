#!/usr/bin/env python3
"""Record the whole desktop on GNOME/Wayland through the xdg-desktop-portal ScreenCast API.

Evidence tooling only (B1 baseline, 2026-12-18). The first call shows a GNOME 'share screen' dialog that
only the user can accept; the restore token is then kept in ~/.cache so later clips do not ask again.

    record_wayland.py <name.mp4> [--seconds N]     # writes <name>_000.mp4, _001.mp4 ...; stops on SIGINT/SIGTERM or after N seconds
    record_wayland.py --shot <out.png>             # one frame

Output: H.264, 1280x720, 15 fps (x264enc via GStreamer; no ffmpeg on this machine).
"""
import argparse
import os
import signal
import subprocess
import sys
from pathlib import Path

import gi

gi.require_version('Gio', '2.0')
from gi.repository import Gio, GLib  # noqa: E402

TOKEN_FILE = Path.home() / '.cache' / 'langrobot_screencast_token'
BUS = 'org.freedesktop.portal.Desktop'
PATH = '/org/freedesktop/portal/desktop'
SC = 'org.freedesktop.portal.ScreenCast'


def portal_session(timeout_s: int = 120):
    """Return (pipewire_fd, node_id, keep-alive objects) after the user accepted the dialog."""
    conn = Gio.bus_get_sync(Gio.BusType.SESSION, None)
    loop = GLib.MainLoop()
    sender = conn.get_unique_name()[1:].replace('.', '_')
    state: dict = {'n': 0}

    def call(method, sig, *args):
        """Call a ScreenCast method whose last argument is an a{sv} options dict; wait for its Response."""
        state['n'] += 1
        tok = f'lr{os.getpid()}_{state["n"]}'
        args[-1]['handle_token'] = GLib.Variant('s', tok)
        req = f'/org/freedesktop/portal/desktop/request/{sender}/{tok}'
        result: dict = {}

        def on_resp(_c, _s, _p, _i, _sig, params):
            result['code'], result['data'] = params[0], params[1]
            loop.quit()

        sub = conn.signal_subscribe(BUS, 'org.freedesktop.portal.Request', 'Response', req, None,
                                    Gio.DBusSignalFlags.NONE, on_resp)
        conn.call_sync(BUS, PATH, SC, method, GLib.Variant(sig, args), None, Gio.DBusCallFlags.NONE, -1, None)
        GLib.timeout_add_seconds(timeout_s, loop.quit)
        loop.run()
        conn.signal_unsubscribe(sub)
        if result.get('code') != 0:
            sys.exit(f'portal call {method} failed or was declined: {result}')
        return result['data']

    tok = f'lrsess{os.getpid()}'
    created = call('CreateSession', '(a{sv})', {'session_handle_token': GLib.Variant('s', tok)})
    session = created['session_handle']
    opts = {'types': GLib.Variant('u', 1), 'cursor_mode': GLib.Variant('u', 2),
            'persist_mode': GLib.Variant('u', 2)}
    if TOKEN_FILE.exists():
        opts['restore_token'] = GLib.Variant('s', TOKEN_FILE.read_text().strip())
    call('SelectSources', '(oa{sv})', session, opts)
    started = call('Start', '(osa{sv})', session, '', {})
    if 'restore_token' in started:
        TOKEN_FILE.parent.mkdir(parents=True, exist_ok=True)
        TOKEN_FILE.write_text(started['restore_token'])
        TOKEN_FILE.chmod(0o600)
    node = started['streams'][0][0]
    ret, fds = conn.call_with_unix_fd_list_sync(
        BUS, PATH, SC, 'OpenPipeWireRemote',
        GLib.Variant('(oa{sv})', (session, {})), GLib.VariantType('(h)'),
        Gio.DBusCallFlags.NONE, -1, None, None)
    return fds.get(ret.unpack()[0]), node, (conn, session)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--seconds', type=int, default=0)
    ap.add_argument('--shot', action='store_true')
    a = ap.parse_args()
    fd, node, _keep = portal_session()
    src = f'pipewiresrc fd={fd} path={node} do-timestamp=true'
    if a.shot:
        # the first PipeWire buffers can be partial (damage-only) frames: keep a rolling window of frames
        # and use the last one
        tmp = Path(a.out).with_suffix('.frames')
        tmp.mkdir(exist_ok=True)
        pipe = (f'{src} num-buffers=40 ! videoconvert ! videoscale ! video/x-raw,width=1366,height=768 '
                f'! pngenc ! multifilesink location={tmp}/f%04d.png max-files=3')
    else:
        # 120 s segments <name>_000.mp4, ... keep every file well under the 25 MB git limit at 1.2 Mbit/s
        base = str(Path(a.out).with_suffix(''))
        pipe = (f'{src} ! videorate ! video/x-raw,framerate=15/1 ! videoconvert ! videoscale '
                f'! video/x-raw,width=1280,height=720 ! x264enc tune=zerolatency speed-preset=veryfast '
                f'bitrate=1200 key-int-max=30 ! video/x-h264,stream-format=avc,alignment=au '
                f'! splitmuxsink location={base}_%03d.mp4 max-size-time=120000000000 muxer-factory=mp4mux')
    proc = subprocess.Popen(['gst-launch-1.0', '-e', *([] if os.environ.get('REC_DEBUG') else ['-q']), *pipe.split()], pass_fds=(fd,))

    def stop(*_):
        proc.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if a.seconds:
        signal.signal(signal.SIGALRM, stop)
        signal.alarm(a.seconds)
    rc = proc.wait()
    if a.shot and rc == 0:
        last = sorted(Path(a.out).with_suffix('.frames').glob('f*.png'))[-1]
        last.replace(a.out)
        for f in last.parent.glob('f*.png'):
            f.unlink()
        last.parent.rmdir()
    return rc


if __name__ == '__main__':
    sys.exit(main())
