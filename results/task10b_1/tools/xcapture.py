"""Per-window X11 capture through libX11 (ctypes) and H.264 encoding with OpenCV (Task 10B.1 tool, no new packages).

WSLg's XWayland does not allow reading the root window (BadMatch), but a mapped top-level window can be read with
XGetImage. Each frame's wall-clock time (time.monotonic) is logged so the video can be related to the ROS data.

  python3 xcapture.py list
  python3 xcapture.py shot  <name substring> <out.png>
  python3 xcapture.py record <name substring> <out.mp4> <seconds> [--fps 10] [--times out.csv] [--width 1280]
                             [--hud status.json]      (seconds 0 = until SIGINT/SIGTERM)

--hud: a JSON file {"lines": [[text, [b, g, r]], ...]} rewritten by the experiment harness; its current content is drawn
as a status bar on every frame (text comes from the live ROS data, nothing is drawn that the harness did not measure).
"""

import argparse
import ctypes
import ctypes.util
import json
import signal
import sys
import time

import cv2
import numpy as np

X = ctypes.CDLL(ctypes.util.find_library('X11'))


class XImage(ctypes.Structure):
    _fields_ = [('width', ctypes.c_int), ('height', ctypes.c_int), ('xoffset', ctypes.c_int), ('format', ctypes.c_int),
                ('data', ctypes.POINTER(ctypes.c_char)), ('byte_order', ctypes.c_int), ('bitmap_unit', ctypes.c_int),
                ('bitmap_bit_order', ctypes.c_int), ('bitmap_pad', ctypes.c_int), ('depth', ctypes.c_int),
                ('bytes_per_line', ctypes.c_int), ('bits_per_pixel', ctypes.c_int)]


class XWindowAttributes(ctypes.Structure):
    _fields_ = [('x', ctypes.c_int), ('y', ctypes.c_int), ('width', ctypes.c_int), ('height', ctypes.c_int),
                ('border_width', ctypes.c_int), ('depth', ctypes.c_int), ('visual', ctypes.c_void_p),
                ('root', ctypes.c_ulong), ('cls', ctypes.c_int), ('bit_gravity', ctypes.c_int),
                ('win_gravity', ctypes.c_int), ('backing_store', ctypes.c_int), ('backing_planes', ctypes.c_ulong),
                ('backing_pixel', ctypes.c_ulong), ('save_under', ctypes.c_int), ('colormap', ctypes.c_ulong),
                ('map_installed', ctypes.c_int), ('map_state', ctypes.c_int), ('all_event_masks', ctypes.c_long),
                ('your_event_mask', ctypes.c_long), ('do_not_propagate_mask', ctypes.c_long),
                ('override_redirect', ctypes.c_int), ('screen', ctypes.c_void_p)]


X.XOpenDisplay.restype = ctypes.c_void_p
X.XOpenDisplay.argtypes = [ctypes.c_char_p]
X.XDefaultRootWindow.restype = ctypes.c_ulong
X.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
X.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
                         ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)), ctypes.POINTER(ctypes.c_uint)]
X.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_char_p)]
X.XGetWindowAttributes.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(XWindowAttributes)]
X.XGetImage.restype = ctypes.POINTER(XImage)
X.XGetImage.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int, ctypes.c_uint, ctypes.c_uint,
                        ctypes.c_ulong, ctypes.c_int]
X.XDestroyImage.argtypes = [ctypes.POINTER(XImage)]
X.XFree.argtypes = [ctypes.c_void_p]
X.XSetErrorHandler.argtypes = [ctypes.c_void_p]
_HANDLER = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)
_ERRORS = []


def _on_error(_d, _e):
    _ERRORS.append(1)
    return 0


_KEEP = _HANDLER(_on_error)
X.XSetErrorHandler(_KEEP)


def open_display(name=None):
    d = X.XOpenDisplay(name.encode() if name else None)
    if not d:
        raise RuntimeError('cannot open X display')
    return d


def windows(d):
    """All (id, name, width, height, map_state) below the root, recursively."""
    out = []

    def walk(w, depth):
        root, parent = ctypes.c_ulong(), ctypes.c_ulong()
        kids, n = ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
        if not X.XQueryTree(d, w, ctypes.byref(root), ctypes.byref(parent), ctypes.byref(kids), ctypes.byref(n)):
            return
        for i in range(n.value):
            c = kids[i]
            nm = ctypes.c_char_p()
            name = ''
            if X.XFetchName(d, c, ctypes.byref(nm)) and nm.value:
                name = nm.value.decode('latin1')
                X.XFree(nm)
            at = XWindowAttributes()
            if X.XGetWindowAttributes(d, c, ctypes.byref(at)):
                out.append((c, name, at.width, at.height, at.map_state))
            if depth < 3:
                walk(c, depth + 1)
        if kids:
            X.XFree(kids)
    walk(X.XDefaultRootWindow(d), 0)
    return out


def find(d, substring):
    cands = [w for w in windows(d) if substring.lower() in w[1].lower() and w[4] == 2 and w[2] > 64 and w[3] > 64]
    return max(cands, key=lambda w: w[2] * w[3]) if cands else None


def grab(d, win, width, height):
    """BGR numpy frame of the window, or None on an X error."""
    del _ERRORS[:]
    img = X.XGetImage(d, win, 0, 0, width, height, 0xFFFFFFFF, 2)   # ZPixmap
    if not img or _ERRORS:
        return None
    im = img.contents
    buf = ctypes.string_at(im.data, im.bytes_per_line * im.height)
    arr = np.frombuffer(buf, np.uint8).reshape(im.height, im.bytes_per_line // 4, 4)[:, :im.width, :3].copy()
    X.XDestroyImage(img)
    return arr


def draw_hud(frame, path):
    try:
        lines = json.load(open(path))['lines']
    except (OSError, ValueError, KeyError):
        return
    h, w = frame.shape[:2]
    scale = w / 1280.0 * 0.6
    lh = int(30 * w / 1280.0)
    bar = frame.copy()
    cv2.rectangle(bar, (0, 0), (w, lh * len(lines) + 8), (0, 0, 0), -1)
    cv2.addWeighted(bar, 0.6, frame, 0.4, 0, frame)
    for i, (text, colour) in enumerate(lines):
        cv2.putText(frame, text, (8, lh * (i + 1) - 4), cv2.FONT_HERSHEY_SIMPLEX, scale, tuple(colour), 1, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['list', 'shot', 'record'])
    ap.add_argument('name', nargs='?')
    ap.add_argument('out', nargs='?')
    ap.add_argument('seconds', nargs='?', type=float, default=5.0)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--times')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--hud')
    a = ap.parse_args()
    d = open_display()
    if a.cmd == 'list':
        for w in windows(d):
            print(hex(w[0]), repr(w[1]), w[2], w[3], 'map_state', w[4])
        return 0
    w = find(d, a.name)
    if not w:
        print('no mapped window matching %r' % a.name, file=sys.stderr)
        return 2
    frame = grab(d, w[0], w[2], w[3])
    if frame is None:
        print('XGetImage failed for %s' % w[1], file=sys.stderr)
        return 3
    if a.cmd == 'shot':
        cv2.imwrite(a.out, frame)
        print('saved %s %dx%d mean=%.1f std=%.1f' % (a.out, w[2], w[3], frame.mean(), frame.std()))
        return 0
    height = int(round(a.width * w[3] / w[2] / 2.0)) * 2
    size = (a.width, height)
    vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'avc1'), a.fps, size)
    if not vw.isOpened():
        print('cannot open VideoWriter', file=sys.stderr)
        return 4
    times = open(a.times, 'w') if a.times else None
    if times:
        times.write('frame,wall_monotonic_s,ok\n')
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(1))
    t0 = time.monotonic()
    n = bad = 0
    period = 1.0 / a.fps
    nxt = t0
    while not stop and (a.seconds <= 0 or time.monotonic() - t0 < a.seconds):
        now = time.monotonic()
        if now < nxt:
            time.sleep(min(nxt - now, 0.01))
            continue
        nxt += period
        f = grab(d, w[0], w[2], w[3])
        if f is None:
            bad += 1
            if times:
                times.write('%d,%.4f,0\n' % (n, now))
            continue
        f = cv2.resize(f, size, interpolation=cv2.INTER_AREA)
        if a.hud:
            draw_hud(f, a.hud)
        vw.write(f)
        if times:
            times.write('%d,%.4f,1\n' % (n, now))
        n += 1
    vw.release()
    if times:
        times.close()
    print('recorded %d frames (%d failed grabs) in %.1f s to %s' % (n, bad, time.monotonic() - t0, a.out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
