"""xwd decoding: regression test for the 24-bits-per-pixel dumps (sheared, black strip) of pilots A-G."""

import struct

import pytest

pytest.importorskip('PIL')
xi = pytest.importorskip('langrobot_formation.xwd_image')


def make_xwd(w, h, bpp, pixel, bpl=None):
    """A synthetic xwd dump with every pixel = pixel (r, g, b); rows padded to a multiple of 4 bytes."""
    bytes_pp = bpp // 8
    bpl = bpl or ((w * bytes_pp + 3) // 4) * 4
    name = b'win\0'
    header = 100 + len(name)
    words = [header, 7, 2, 24, w, h, 0, 0, 32, 0, 8 if bpp == 24 else 32, bpp, bpl, 5, 0xFF0000, 0xFF00, 0xFF,
             8, 256, 256, w, h, 0, 0, 0]
    head = struct.pack('>25I', *words) + name
    cmap = b'\0' * (256 * 12)
    r, g, b = pixel
    px = bytes((b, g, r)) + (b'\0' if bpp == 32 else b'')
    row = (px * w).ljust(bpl, b'\0')
    return head + cmap + row * h


@pytest.mark.parametrize('bpp', [24, 32])
def test_every_pixel_is_decoded_for_both_pixel_sizes(bpp):
    img = xi.xwd_to_image(make_xwd(13, 5, bpp, (200, 100, 50)))
    assert img.size == (13, 5)
    assert set(img.getdata()) == {(200, 100, 50)}


def test_24_bpp_row_is_not_read_as_four_bytes_per_pixel():
    """Pilot A-G bug: a 24 bpp dump decoded as BGRX showed 75 % of the width, sheared."""
    data = make_xwd(12, 4, 24, (255, 0, 0), bpl=48)  # padded rows like the real 1296 -> 5184 case
    img = xi.xwd_to_image(data)
    assert img.size == (12, 4)
    assert set(img.getdata()) == {(255, 0, 0)}


def test_truncated_dump_is_refused_not_decoded():
    data = make_xwd(13, 5, 24, (1, 2, 3))
    with pytest.raises(ValueError):
        xi.xwd_to_image(data[:-10])
