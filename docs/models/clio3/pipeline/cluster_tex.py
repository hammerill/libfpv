# Instrument cluster face, copied from the owner's two night photos:
# - rev counter: 0..7 (x1000) over ~270 deg from bottom-left, numbers outside
#   the tick ring, dash ticks, dense hatching 6..7, "x1000" under the needle;
# - speedometer: linear 0..210 km/h, needle rests on 0 (bottom-left), big
#   numbers 10, 30 ... 210 outside the ring, small dots on the even tens,
#   dash ticks every 10, parking-brake light lit red on the right;
# - centre LCD: orange, bar gauges left and right, a car with a person icon,
#   "0.0" top right;
# - pink-red needles, everything back-lit orange on black.
import cv2, numpy as np
W, H = 2048, 768
im = np.full((H, W, 3), (10, 9, 10), np.uint8)
OR = (30, 120, 255)     # BGR, back-lit orange
DIM = (20, 70, 170)
NEED = (90, 40, 245)    # pink-red needle
F = cv2.FONT_HERSHEY_DUPLEX


def text(t, c, scale, col=OR, th=3):
    sz = cv2.getTextSize(t, F, scale, th)[0]
    cv2.putText(im, t, (int(c[0] - sz[0] / 2), int(c[1] + sz[1] / 2)), F, scale, col, th, cv2.LINE_AA)


def dash(cx, cy, a, r0, r1, w, col=OR):
    ca, sa = np.cos(a), -np.sin(a)
    t = np.array([-sa, ca]) * w / 2
    p0 = np.array([cx + r0 * ca, cy + r0 * sa]); p1 = np.array([cx + r1 * ca, cy + r1 * sa])
    cv2.fillConvexPoly(im, np.array([p0 - t, p1 - t, p1 + t, p0 + t]).astype(np.int32), col, cv2.LINE_AA)


def needle(cx, cy, a, r):
    dash(cx, cy, a, -30, r, 12, NEED)
    cv2.circle(im, (cx, cy), 30, (16, 14, 16), -1, cv2.LINE_AA)


A0, A1 = np.radians(215), np.radians(-55)   # sweep, bottom-left to bottom-right
# --- rev counter ---
cx, cy, R = 500, 400, 270
cv2.circle(im, (cx, cy), R + 50, (22, 20, 22), 6, cv2.LINE_AA)
for k in range(0, 7 * 4 + 1):  # a dash every 250 rpm
    v = k / 4; a = A0 + (A1 - A0) * v / 7
    major = k % 4 == 0
    dash(cx, cy, a, R - (44 if major else 30), R, 14 if major else 10)
for k in range(1, 30):  # hatching 6..7
    v = 6 + k / 30; a = A0 + (A1 - A0) * v / 7
    dash(cx, cy, a, R - 26, R, 4)
for n in range(1, 8):
    a = A0 + (A1 - A0) * n / 7
    text(str(n), (cx + (R + 34) * np.cos(a), cy - (R + 34) * np.sin(a)), 1.9)
text("x1000", (cx + (R - 80) * np.cos(A0) + 20, cy - (R - 80) * np.sin(A0)), 0.9, OR, 2)
needle(cx, cy, A0, R - 20)
# --- speedometer ---
cx, cy = 1548, 400
cv2.circle(im, (cx, cy), R + 50, (22, 20, 22), 6, cv2.LINE_AA)
ang = lambda v: A0 + (A1 - A0) * v / 210
for v in range(0, 211, 10):
    big = v % 20 == 10 or v == 0
    dash(cx, cy, ang(v), R - (44 if big else 30), R, 14 if big else 10)
for v in range(5, 211, 10):  # half ticks
    dash(cx, cy, ang(v), R - 18, R, 6)
for v in range(10, 211, 20):
    a = ang(v); text(str(v), (cx + (R + 46) * np.cos(a), cy - (R + 46) * np.sin(a)), 1.5)
for v in range(0, 211, 20):  # the small dots on the even tens
    a = ang(v); cv2.circle(im, (int(cx + (R + 34) * np.cos(a)), int(cy - (R + 34) * np.sin(a))), 6, OR, -1, cv2.LINE_AA)
text("km/h", (cx + 150, cy + 230), 1.0, OR, 2)
# parking brake light: (!) in a circle with brackets, lit red
px, py = cx + 175, cy + 40
cv2.circle(im, (px, py), 30, (40, 40, 255), 5, cv2.LINE_AA)
cv2.ellipse(im, (px, py), (44, 44), 0, 140, 220, (40, 40, 255), 5, cv2.LINE_AA)
cv2.ellipse(im, (px, py), (44, 44), 0, -40, 40, (40, 40, 255), 5, cv2.LINE_AA)
cv2.line(im, (px, py - 16), (px, py + 6), (40, 40, 255), 6, cv2.LINE_AA)
cv2.circle(im, (px, py + 17), 4, (40, 40, 255), -1, cv2.LINE_AA)
needle(cx, cy, A0, R - 20)
# --- centre LCD ---
x0, y0, x1, y1 = 874, 160, 1174, 400
cv2.rectangle(im, (x0, y0), (x1, y1), (25, 105, 235), -1)
SEG = (10, 30, 60)
for i in range(8):  # left bar gauge (fuel), right (temperature): stacked segments
    y = y1 - 20 - i * 25
    cv2.rectangle(im, (x0 + 10, y - 18), (x0 + 40, y), SEG, -1 if i < 6 else 2)
    cv2.rectangle(im, (x1 - 40, y - 18), (x1 - 10, y), SEG, -1 if i < 4 else 2)
text("0.0", (x1 - 95, y0 + 45), 1.6, SEG, 4)
cv2.putText(im, "L", (x1 - 150, y0 + 85), F, 0.8, SEG, 2, cv2.LINE_AA)
# car (side view) with a person (seat) icon beside it
car = np.array([[960, 300], [975, 270], [1010, 255], [1060, 255], [1085, 275], [1110, 282], [1112, 300]], np.int32)
cv2.polylines(im, [car], True, SEG, 4, cv2.LINE_AA)
cv2.circle(im, (985, 302), 11, SEG, 3, cv2.LINE_AA); cv2.circle(im, (1090, 302), 11, SEG, 3, cv2.LINE_AA)
cv2.circle(im, (912, 262), 9, SEG, -1, cv2.LINE_AA)
cv2.line(im, (912, 272), (912, 300), SEG, 6); cv2.line(im, (912, 300), (935, 300), SEG, 6); cv2.line(im, (930, 300), (935, 318), SEG, 5)
cv2.line(im, (900, 270), (902, 305), SEG, 4)
# warm glow on the hood's lower edge
glow = np.zeros_like(im); cv2.ellipse(glow, (W // 2, 0), (W // 2, 90), 0, 0, 180, (20, 30, 120), -1)
im = cv2.add(im, cv2.GaussianBlur(glow, (0, 0), 30))
cv2.imwrite("cluster_tex.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 92])
