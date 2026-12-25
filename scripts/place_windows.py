#!/usr/bin/env python3
"""Arrange the demo windows on the primary monitor (X11, no wmctrl needed).

    python3 scripts/place_windows.py [--repeat 60]

Finds windows by title with xwininfo and moves/resizes/raises them through
libX11 (ctypes). With --repeat N it keeps placing (and raising) every 2 s for N
seconds, because Gazebo and RViz open late.
Layout (1920x1080 primary, top bar ~32 px):

    +-----------------+---------------------------+
    | RViz            | terminal (command+timeline)|
    |                 +---------------------------+
    |                 | live plot                 |
    +-----------------+---------------------------+
    Gazebo -> second monitor (not recorded).
"""
import argparse
import ctypes
import re
import subprocess
import time

TOP = 32          # GNOME top bar
BOTTOM = 1020     # dock at the bottom of the screen
SPLIT = 470       # terminal above, live plot below (right column)
LEFT_W = 760      # RViz column
LAYOUT = [  # (title regex, x, y, w, h), raised in this order (last = on top)
    # Gazebo goes to the second monitor (x >= 1920), which is not recorded:
    # its wide 3D view shows little, RViz shows the robot on the map.
    (r'Gazebo Sim', 1920, TOP, 1280, 800),
    (r'RViz', 0, TOP, LEFT_W, BOTTOM - TOP),
    (r'^Figure 1$', LEFT_W, SPLIT, 1920 - LEFT_W, BOTTOM - SPLIT),
    (r'^FTL demo', LEFT_W, TOP, 1920 - LEFT_W, SPLIT - TOP - 8),
]
# Until RViz is up the terminal covers the whole primary monitor, so the
# typed command is readable and no other window is recorded.
TERMINAL_FULL = (r'^FTL demo', 0, TOP, 1920, BOTTOM - TOP)


def find_windows():
    out = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True,
                         text=True).stdout
    wins = []
    for line in out.splitlines():
        m = re.match(r'\s*(0x[0-9a-f]+) "(.*)":', line)
        if m:
            wins.append((int(m.group(1), 16), m.group(2)))
    return wins


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repeat', type=float, default=0.0)
    args = ap.parse_args()
    x11 = ctypes.cdll.LoadLibrary('libX11.so.6')
    x11.XOpenDisplay.restype = ctypes.c_void_p
    dpy = x11.XOpenDisplay(None)
    if not dpy:
        raise SystemExit('cannot open X display')
    dpy = ctypes.c_void_p(dpy)
    end = time.time() + args.repeat
    while True:
        wins = find_windows()
        rviz_up = any(re.search(r'RViz', t) for _, t in wins)
        layout = LAYOUT if rviz_up else [TERMINAL_FULL]
        for pattern, x, y, w, h in layout:
            for wid, title in wins:
                if re.search(pattern, title):
                    x11.XMoveResizeWindow(dpy, ctypes.c_ulong(wid), x, y, w, h)
                    x11.XRaiseWindow(dpy, ctypes.c_ulong(wid))
        x11.XFlush(dpy)
        if time.time() >= end:
            break
        time.sleep(0.5 if not rviz_up else 2.0)


if __name__ == '__main__':
    main()
