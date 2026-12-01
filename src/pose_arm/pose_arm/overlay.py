"""Camera preview overlay: shows exactly which joints the robot is using.

Pure OpenCV/NumPy, no ROS or MediaPipe dependency (so it can be tested alone).
The image is mirrored, like a mirror: your RIGHT arm appears on the right.
"""
import cv2
import numpy as np

JOINT_NAMES = ('shoulder', 'elbow', 'wrist')
# BGR colours for shoulder, elbow, wrist
JOINT_COLORS = ((255, 120, 0), (0, 200, 255), (0, 255, 0))
GREEN, RED, ORANGE, WHITE, GREY = (0, 220, 0), (0, 0, 255), (0, 165, 255), (255, 255, 255), (150, 150, 150)
EDGE = 0.03  # landmark closer than 3% of the frame to a border counts as "at the edge"


def _put(img, text, org, color=WHITE, scale=0.6, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_overlay(frame_bgr, landmarks, idx, arm, min_vis, angle, fps, latency_ms,
                 connections=(), hands=(), extra=()):
    """Return a mirrored copy of the frame with the overlay drawn.

    landmarks: sequence of objects with .x .y .visibility (normalised image coords), or None
    idx:       (shoulder, elbow, wrist) landmark indices
    hands:     list of (points, colour); points = [(x, y), ...] normalised image coords
    extra:     list of (text, colour) status lines drawn above the bottom bar
    """
    h, w = frame_bgr.shape[:2]
    out = cv2.flip(frame_bgr, 1)

    def px(lm):
        return (int(np.clip((1.0 - lm.x) * w, 0, w - 1)), int(np.clip(lm.y * h, 0, h - 1)))

    problems = []
    tracked = False
    if landmarks is None:
        problems.append('No person found - step back until shoulders are in view')
    else:
        # faint full-body skeleton for context
        for a, b in connections:
            la, lb = landmarks[a], landmarks[b]
            if la.visibility > 0.3 and lb.visibility > 0.3:
                cv2.line(out, px(la), px(lb), GREY, 1, cv2.LINE_AA)

        pts = []
        for name, i, col in zip(JOINT_NAMES, idx, JOINT_COLORS):
            lm = landmarks[i]
            seen = lm.visibility >= min_vis
            at_edge = not (EDGE <= lm.x <= 1 - EDGE and EDGE <= lm.y <= 1 - EDGE)
            if not seen:
                problems.append('%s not visible' % name)
            elif at_edge:
                problems.append('%s at edge of frame' % name)
            pts.append((name, px(lm), col, seen and not at_edge, lm.visibility))

        tracked = all(p[3] for p in pts)
        line_col = GREEN if tracked else ORANGE
        cv2.line(out, pts[0][1], pts[1][1], line_col, 4, cv2.LINE_AA)
        cv2.line(out, pts[1][1], pts[2][1], line_col, 4, cv2.LINE_AA)
        for name, p, col, good, vis in pts:
            cv2.circle(out, p, 11, col if good else RED, -1, cv2.LINE_AA)
            cv2.circle(out, p, 12, WHITE, 2, cv2.LINE_AA)
            _put(out, '%s %.0f%%' % (name, vis * 100), (p[0] + 16, p[1] + 5),
                 col if good else RED, 0.5, 1)

    # top bar: status
    if tracked:
        _put(out, 'TRACKING your %s arm' % arm, (10, 25), GREEN, 0.7)
        if angle == angle:  # not NaN
            _put(out, 'elbow angle: %.0f deg' % angle, (10, 52), WHITE, 0.6)
    else:
        _put(out, 'NOT TRACKING (%s arm)' % arm, (10, 25), RED, 0.7)
        for k, msg in enumerate(problems[:3]):
            _put(out, msg, (10, 52 + 24 * k), ORANGE, 0.6)

    for pts, col in hands:
        for x, y in pts:
            p = (int(np.clip((1.0 - x) * w, 0, w - 1)), int(np.clip(y * h, 0, h - 1)))
            cv2.circle(out, p, 3, col, -1, cv2.LINE_AA)
    for k, (text, col) in enumerate(reversed(list(extra))):
        _put(out, text, (10, h - 40 - 26 * k), col, 0.65)

    _put(out, '%.0f FPS  %.0f ms' % (fps, latency_ms), (10, h - 12), GREY, 0.5, 1)
    _put(out, 'mirror view', (w - 120, h - 12), GREY, 0.5, 1)
    return out
