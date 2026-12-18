"""xwd dump -> PIL image (ROS-free). Used by langrobot_bringup/scripts/validation/screenshot.py.

Root cause of the sheared / colour-noisy screenshots with a black strip on the right (found 2026-12-18):
the xwd header of GL windows (RViz, Gazebo GUI) and of Xephyr says ``bits_per_pixel = 24`` with
``bytes_per_line`` padded to a multiple of 4 (1296 px -> 5184 bytes). The old code always decoded 4 bytes per
pixel (BGRX): every row was read 33 % too wide (content 972 of 1296 px, black strip) and the channels were
shifted (shear, colour noise). Windows whose header says 32 bits per pixel (e.g. a plain Tk window) were
decoded correctly, which hid the bug.
"""
import struct

HEADER_WORDS = 25
_FIELDS = ('header', 'version', 'format', 'depth', 'width', 'height', 'xoffset', 'byteorder', 'bitmap_unit',
           'bitmap_bit_order', 'bitmap_pad', 'bits_per_pixel', 'bytes_per_line', 'visual_class', 'red_mask',
           'green_mask', 'blue_mask', 'bits_per_rgb', 'colormap_entries', 'ncolors')


def parse_header(data):
    words = struct.unpack('>25I', data[: 4 * HEADER_WORDS])
    return dict(zip(_FIELDS, words, strict=False))


def xwd_to_image(data):
    """Decode a ZPixmap TrueColor xwd dump (little endian, red mask 0xff0000) into an RGB PIL image."""
    from PIL import Image

    h = parse_header(data)
    if h['format'] != 2 or h['red_mask'] != 0xFF0000 or h['blue_mask'] != 0xFF or h['byteorder'] != 0:
        raise ValueError(f'unsupported xwd layout: {h}')
    off = h['header'] + h['ncolors'] * 12
    w, ht, bpl, bpp = h['width'], h['height'], h['bytes_per_line'], h['bits_per_pixel']
    raw = data[off : off + bpl * ht]
    if len(raw) != bpl * ht:
        raise ValueError(f'truncated xwd data: {len(raw)} of {bpl * ht} bytes')
    if bpp == 32:
        return Image.frombytes('RGBX', (w, ht), raw, 'raw', 'BGRX', bpl, 1).convert('RGB')
    if bpp == 24:
        return Image.frombytes('RGB', (w, ht), raw, 'raw', 'BGR', bpl, 1)
    raise ValueError(f'unsupported bits_per_pixel {bpp}')
