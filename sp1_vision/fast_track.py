"""Fast live analysis: the ball tracked through small crops while it flies
(design docs/superpowers/specs/2026-12-01-fast-live-analysis-design.md).

- CropReference / crop_candidates: strobe_event.PositiveReference's two-image
  difference model and frame_analysis.ball_candidates, evaluated in a crop
  only. The 2026-12-01 spike: a whole chip's decode + difference + Hough cost
  ~0.5 s this way against several seconds over whole frames.
"""

import numpy as np

from sp1_vision import frame_analysis, strobe_event


def clip_box(u, v, half, shape):
    """(x0, y0, x1, y1) of the square of half-size `half` round (u, v), clipped
    to an image of shape (rows, cols); None when nothing is left."""
    h, w = shape[:2]
    x0, x1 = int(max(0, np.floor(u - half))), int(min(w, np.ceil(u + half)))
    y0, y1 = int(max(0, np.floor(v - half))), int(min(h, np.ceil(v + half)))
    if x1 <= x0 or y1 <= y0:
        return None
    return x0, y0, x1, y1


class CropReference(object):
    """The still scene as PositiveReference models it (median of the darker
    and of the brighter half of the frames), its difference taken in a box."""

    def __init__(self, frames):
        r = strobe_event.PositiveReference(frames)
        self.a, self.b = r.a, r.b

    def positive(self, img, box):
        """uint8 positive image of the box: img minus the best fit
        ca * a + cb * b over the box, clipped at 0, scaled to 220 at the
        99.9th percentile (at least POSITIVE_MIN_TOP), as
        PositiveReference.positive does over the whole frame."""
        x0, y0, x1, y1 = box
        a = self.a[y0:y1, x0:x1]
        b = self.b[y0:y1, x0:x1]
        f = img[y0:y1, x0:x1].astype(np.float32)
        aa, ab, bb = float((a * a).sum()), float((a * b).sum()), float((b * b).sum())
        inv = np.linalg.pinv(np.array([[aa, ab], [ab, bb]], dtype=np.float64))
        ca, cb = inv @ np.array([float((f * a).sum()), float((f * b).sum())])
        d = np.clip(f - ca * a - cb * b, 0, None)
        top = max(float(np.percentile(d, 99.9)), strobe_event.POSITIVE_MIN_TOP)
        return np.clip(d * (220.0 / top), 0, 255).astype(np.uint8)


def crop_candidates(ref, img, box, low, high):
    """frame_analysis.ball_candidates on the box's positive image, in
    full-frame pixels [(u, v, r)]; [] for a box narrower than a ball."""
    if box is None:
        return []
    x0, y0, x1, y1 = box
    if x1 - x0 < 2 * low or y1 - y0 < 2 * low:
        return []
    pos = ref.positive(img, box)
    return [(u + x0, v + y0, r) for u, v, r in frame_analysis.ball_candidates(pos, low, high)]
