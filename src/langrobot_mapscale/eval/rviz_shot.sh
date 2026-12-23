#!/usr/bin/env bash
# Screenshot of the RViz window on the desktop:  rviz_shot.sh <out.png>   (X11 / XWayland; needs xwininfo, xwd)
OUT=$1
export DISPLAY=${DISPLAY:-:0}
W=$(xwininfo -root -tree 2>/dev/null | grep -i "rviz" | head -1 | awk '{print $1}')
[ -n "$W" ] || { echo "no RViz window" >&2; exit 1; }
TMP=$(mktemp --suffix=.xwd); trap 'rm -f "$TMP"' EXIT
xwd -id "$W" -out "$TMP" || exit 1
python3 - "$TMP" "$OUT" <<'PY'
import struct, sys
import cv2
import numpy as np
b = open(sys.argv[1], 'rb').read()
h = struct.unpack('>25I', b[:100])
size, w, ht, bpl, ncol = h[0], h[4], h[5], h[12], h[19]
off = size + ncol * 12
px = np.frombuffer(b[off:off + bpl * ht], np.uint8).reshape(ht, bpl)[:, :w * 4].reshape(ht, w, 4)
cv2.imwrite(sys.argv[2], px[:, :, :3])
print(f'{sys.argv[2]}: {w} x {ht}')
PY
