#!/usr/bin/env python3
"""Colour-invariant shape template for overhead Sphero detection.

The pattern is a circular ball with a square LED matrix in the middle and two
bright point LEDs on opposite sides. The points rotate with the robot's heading,
so matching runs over a bank of rotated templates; the best-matching angle is the
robot's orientation.

Geometry measured from the overhead global-shutter camera at 1280x720:
    ball diameter        ~34 px
    matrix square        ~28 px
    point separation     ~26 px (radius 13, diametrically opposed)
"""
import cv2
import numpy as np

BALL_D = 34
SQUARE = 28
PT_SEP = 26
PT_R = 3


def build_template(ball_d=BALL_D, square=SQUARE, pt_sep=PT_SEP, pt_r=PT_R):
    """Grayscale template. Values are relative brightness, not absolute levels --
    matching is done with normalised correlation so only the pattern matters."""
    size = ball_d + 6 + (ball_d % 2 == 0)      # odd, with margin
    c = size // 2
    t = np.zeros((size, size), np.float32)
    cv2.circle(t, (c, c), ball_d // 2, 0.25, -1)          # ball body
    h = square // 2
    cv2.rectangle(t, (c - h, c - h), (c + h, c + h), 0.55, -1)  # matrix
    r = pt_sep // 2
    cv2.circle(t, (c - r, c), pt_r, 1.0, -1)              # point LEDs
    cv2.circle(t, (c + r, c), pt_r, 1.0, -1)
    return cv2.GaussianBlur(t, (3, 3), 0)


def rotate(t, deg):
    c = t.shape[0] / 2 - 0.5
    m = cv2.getRotationMatrix2D((c, c), deg, 1.0)
    return cv2.warpAffine(t, m, t.shape[::-1], flags=cv2.INTER_LINEAR)


def bank(t, step=15):
    """Points are symmetric in grayscale, so 180 deg covers all headings."""
    return [(d, rotate(t, d)) for d in range(0, 180, step)]


def detect(gray, tbank, thresh=0.45, min_sep=20, min_bright=60):
    """Return [(x, y, score, angle)] -- centres in image coords.

    Normalised correlation is contrast-invariant, so on a near-black arena it
    scores sensor noise almost as highly as a real robot. min_bright gates the
    search to regions that actually contain a lit robot.
    """
    best = None
    for deg, t in tbank:
        r = cv2.matchTemplate(gray.astype(np.float32), t, cv2.TM_CCOEFF_NORMED)
        if best is None:
            best = r.copy()
            ang = np.full(r.shape, deg, np.float32)
        else:
            m = r > best
            best[m] = r[m]
            ang[m] = deg
    off = tbank[0][1].shape[0] // 2
    # suppress everything that is not near a genuinely bright object
    bright = cv2.dilate((gray >= min_bright).astype(np.uint8),
                        np.ones((off * 2 + 1,) * 2, np.uint8))
    best[bright[off:off + best.shape[0], off:off + best.shape[1]] == 0] = -1.0
    hits = []
    work = best.copy()
    while True:
        _, mx, _, loc = cv2.minMaxLoc(work)
        if mx < thresh:
            break
        x, y = loc[0] + off, loc[1] + off
        hits.append((x, y, float(mx), float(ang[loc[1], loc[0]])))
        cv2.circle(work, loc, min_sep, 0.0, -1)   # non-max suppression
    return hits


def detect_roi(gray, tbank, thresh=0.45, min_bright=60, min_area=30):
    """Same as detect() but only correlates around bright candidates.

    Full-frame matching spends nearly all its time on empty arena. Candidates
    come from the brightness mask first, then the rotation bank runs on a small
    window per candidate -- same results, ~2 orders of magnitude less work.
    """
    ts = tbank[0][1].shape[0]
    half = ts // 2
    mask = cv2.dilate((gray >= min_bright).astype(np.uint8),
                      np.ones((half, half), np.uint8))
    n, lbl, stats, cent = cv2.connectedComponentsWithStats(mask, 8)
    hits = []
    H, W = gray.shape
    for i in range(1, n):
        if stats[i, 4] < min_area:
            continue
        cx, cy = int(cent[i][0]), int(cent[i][1])
        pad = half + 4
        x0, y0 = max(0, cx - pad), max(0, cy - pad)
        x1, y1 = min(W, cx + pad), min(H, cy + pad)
        win = gray[y0:y1, x0:x1].astype(np.float32)
        if win.shape[0] < ts or win.shape[1] < ts:
            continue
        bs, bl, ba = -1.0, None, 0.0
        for deg, t in tbank:
            r = cv2.matchTemplate(win, t, cv2.TM_CCOEFF_NORMED)
            _, mx, _, loc = cv2.minMaxLoc(r)
            if mx > bs:
                bs, bl, ba = mx, loc, deg
        if bs >= thresh:
            hits.append((x0 + bl[0] + half, y0 + bl[1] + half, float(bs), ba))
    return hits


if __name__ == "__main__":
    import sys
    t = build_template()
    cv2.imwrite("sphero_template.png", (t * 255).astype(np.uint8))
    big = cv2.resize((t * 255).astype(np.uint8), None, fx=8, fy=8,
                     interpolation=cv2.INTER_NEAREST)
    cv2.imwrite("sphero_template_zoom.png", big)
    print(f"template {t.shape[0]}x{t.shape[1]}, saved sphero_template.png")

    src = sys.argv[1] if len(sys.argv) > 1 else "stream_now.jpg"
    im = cv2.imread(src)
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    hits = detect(g, bank(t))
    print(f"\n{len(hits)} detections in {src}:")
    for x, y, s, a in hits:
        print(f"  ({x:4d},{y:4d})  score {s:.3f}  heading {a:5.1f} deg")
    vis = im.copy()
    for x, y, s, a in hits:
        cv2.circle(vis, (x, y), BALL_D // 2, (0, 255, 255), 1)
        th = np.deg2rad(a)
        d = PT_SEP // 2
        cv2.line(vis, (int(x - d*np.cos(th)), int(y - d*np.sin(th))),
                 (int(x + d*np.cos(th)), int(y + d*np.sin(th))), (0, 255, 0), 1)
        cv2.putText(vis, f"{s:.2f}", (x + 22, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 255, 255), 1)
    cv2.imwrite("template_match.jpg", vis)
    print("overlay saved template_match.jpg")
