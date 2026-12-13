#!/usr/bin/env python3
"""Save the actual contents of a named WSLg X11 application window."""

import argparse
import ctypes as c
import ctypes.util
import re

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("title_pattern")
    parser.add_argument("output")
    args = parser.parse_args()
    x11 = c.CDLL(ctypes.util.find_library("X11"))
    window = c.c_ulong
    display = c.c_void_p
    x11.XOpenDisplay.argtypes, x11.XOpenDisplay.restype = [c.c_char_p], display
    x11.XDefaultRootWindow.argtypes, x11.XDefaultRootWindow.restype = [display], window
    x11.XQueryTree.argtypes = [display, window, c.POINTER(window), c.POINTER(window),
                             c.POINTER(c.POINTER(window)), c.POINTER(c.c_uint)]
    x11.XFetchName.argtypes = [display, window, c.POINTER(c.c_char_p)]
    x11.XFree.argtypes = [c.c_void_p]
    x11.XGetGeometry.argtypes = [display, window, c.POINTER(window), c.POINTER(c.c_int),
                               c.POINTER(c.c_int), *[c.POINTER(c.c_uint)] * 4]

    class XImage(c.Structure):
        _fields_ = [
            ("width", c.c_int), ("height", c.c_int), ("xoffset", c.c_int), ("format", c.c_int),
            ("data", c.c_void_p), ("byte_order", c.c_int), ("bitmap_unit", c.c_int),
            ("bitmap_bit_order", c.c_int), ("bitmap_pad", c.c_int), ("depth", c.c_int),
            ("bytes_per_line", c.c_int), ("bits_per_pixel", c.c_int),
        ]

    x11.XGetImage.argtypes = [display, window, c.c_int, c.c_int, c.c_uint, c.c_uint, c.c_ulong, c.c_int]
    x11.XGetImage.restype = c.POINTER(XImage)
    x11.XDestroyImage.argtypes = [c.POINTER(XImage)]
    x11.XCloseDisplay.argtypes = [display]
    connection = x11.XOpenDisplay(None)
    if not connection:
        raise SystemExit("Cannot open WSLg X display")
    try:
        pending = [x11.XDefaultRootWindow(connection)]
        while pending:
            xid = pending.pop()
            name = c.c_char_p()
            if x11.XFetchName(connection, xid, c.byref(name)):
                title = name.value.decode(errors="replace")
                x11.XFree(name)
                if re.search(args.title_pattern, title, re.IGNORECASE):
                    break
            root, parent, children, count = window(), window(), c.POINTER(window)(), c.c_uint()
            if x11.XQueryTree(connection, xid, c.byref(root), c.byref(parent),
                             c.byref(children), c.byref(count)):
                pending.extend(children[i] for i in range(count.value))
                if children:
                    x11.XFree(children)
        else:
            raise SystemExit(f"No active X11 window matched {args.title_pattern}")
        x, y = c.c_int(), c.c_int()
        width, height, border, depth = c.c_uint(), c.c_uint(), c.c_uint(), c.c_uint()
        if not x11.XGetGeometry(connection, xid, c.byref(root), c.byref(x), c.byref(y),
                               c.byref(width), c.byref(height), c.byref(border), c.byref(depth)):
            raise SystemExit("Cannot read application geometry")
        rendered = x11.XGetImage(connection, xid, 0, 0, width, height, c.c_ulong(-1), 2)
        if not rendered or rendered.contents.bits_per_pixel != 32 or rendered.contents.byte_order != 0:
            raise SystemExit("Application window has an unsupported pixel format")
        try:
            captured = rendered.contents
            raw = c.string_at(captured.data, captured.bytes_per_line * captured.height)
            grid = np.frombuffer(raw, dtype=np.uint8).reshape(captured.height, captured.bytes_per_line)
            pixels = grid[:, :captured.width * 4].reshape(captured.height, captured.width, 4)[..., :3]
            if not np.any(pixels) or not cv2.imwrite(args.output, pixels):
                raise SystemExit("Window capture did not produce a visible image")
            print(f"Captured {title} ({captured.width} × {captured.height})")
        finally:
            x11.XDestroyImage(rendered)
    finally:
        x11.XCloseDisplay(connection)


if __name__ == "__main__":
    main()
