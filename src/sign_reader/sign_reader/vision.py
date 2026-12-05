"""Vision helpers for sign_reader. No ROS imports here on purpose, so the
same code can be tested on a laptop with tools/sign_test.py.
"""
from difflib import SequenceMatcher

import cv2
import numpy as np


# Characters OCR often mixes up; only used when *comparing* text.
_OCR_CONFUSIONS = str.maketrans({'l': 'i', '1': 'i', '|': 'i', '0': 'o', '5': 's'})


def similar(a: str, b: str, threshold: float = 0.8) -> bool:
    """Fuzzy match, so OCR variants like 'EXlT' and 'EXIT' count as one."""
    a, b = a.lower().translate(_OCR_CONFUSIONS), b.lower().translate(_OCR_CONFUSIONS)
    return SequenceMatcher(None, a, b).ratio() >= threshold


def sharpness(frame) -> float:
    """Variance of the Laplacian: low = blurry."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def traffic_light_color(crop):
    """'red', 'green' or None (unsure). Counts bright, saturated pixels."""
    if crop.size == 0:
        return None
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)  # OpenCV hue is 0..180
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    lit = (s > 100) & (v > 150)
    red = int((lit & ((h < 10) | (h > 160))).sum())
    green = int((lit & (h > 40) & (h < 95)).sum())
    if max(red, green) < 0.01 * h.size:
        return None
    if red > 2 * green:
        return 'red'
    if green > 2 * red:
        return 'green'
    return None


class YoloDetector:
    """NOT used by the robot any more (sign_reader is OCR only); kept for the
    old bench tool tools/sign_test.py --yolo.

    YOLOv8 / YOLO11 detection model exported to ONNX.

    Output shape is (1, 4 + num_classes, N): cx, cy, w, h, then class scores.
    """

    def __init__(self, path: str, size: int, threads: int = 0):
        """threads > 0 caps the CPU cores used (0 = all), leaving room for Nav2."""
        import onnxruntime as ort
        opts = ort.SessionOptions()
        if threads > 0:
            opts.intra_op_num_threads = threads
            opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(path, sess_options=opts,
                                            providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name
        self.size = size

    def __call__(self, frame, wanted_ids, conf_thr, iou_thr=0.45):
        h, w = frame.shape[:2]
        s = self.size
        scale = min(s / w, s / h)
        nw, nh = round(w * scale), round(h * scale)
        canvas = np.full((s, s, 3), 114, np.uint8)  # letterbox
        canvas[:nh, :nw] = cv2.resize(frame, (nw, nh))
        blob = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None]
        blob = blob.astype(np.float32) / 255.0

        pred = self.session.run(None, {self.input_name: blob})[0][0].T  # (N, 4+C)
        scores = pred[:, 4:]
        cls = scores.argmax(axis=1)
        conf = scores[np.arange(len(cls)), cls]
        keep = (conf >= conf_thr) & np.isin(cls, wanted_ids)
        if not keep.any():
            return []

        pred, cls, conf = pred[keep], cls[keep], conf[keep]
        cx, cy, bw, bh = (pred[:, i] / scale for i in range(4))
        boxes = np.stack([cx - bw / 2, cy - bh / 2, bw, bh], axis=1)
        idx = cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), conf_thr, iou_thr)

        out = []
        for i in np.array(idx).flatten():
            x, y, bw_i, bh_i = boxes[i]
            box = (max(0, int(x)), max(0, int(y)),
                   min(w, int(x + bw_i)), min(h, int(y + bh_i)))
            out.append((int(cls[i]), float(conf[i]), box))
        return out


def text_boxes(ocr, frame, width=960, min_h=12):
    """FAST check for text (RapidOCR detection only, nothing is read).
    Returns [(x1, y1, x2, y2)] in `frame` pixels, tiny / non-line-shaped boxes dropped."""
    h, w = frame.shape[:2]
    s = min(1.0, width / w)
    small = cv2.resize(frame, (int(w * s), int(h * s))) if s < 1.0 else frame
    try:
        result, _ = ocr(small, use_det=True, use_cls=False, use_rec=False)
    except TypeError:                      # old rapidocr: full OCR instead
        result, _ = ocr(small)
    out = []
    for item in result or []:
        pts = np.asarray(item[0] if len(item) == 3 and isinstance(item[1], str) else item,
                         dtype=np.float32)
        x1, y1 = pts.min(axis=0)
        x2, y2 = pts.max(axis=0)
        if y2 - y1 >= min_h and x2 - x1 >= y2 - y1:     # a line of text is wider than tall
            out.append((int(x1 / s), int(y1 / s), int(x2 / s), int(y2 / s)))
    return out


def ocr_lines(ocr, frame, min_conf=0.7, min_len=3):
    """Run RapidOCR; return [(text, score)] top-to-bottom, filtered."""
    result, _ = ocr(frame)
    if not result:
        return []
    rows = sorted(result, key=lambda r: (r[0][0][1], r[0][0][0]))
    return [(text.strip(), float(score)) for _, text, score in rows
            if float(score) >= min_conf and len(text.strip()) >= min_len]


def vote_lines(frames_lines):
    """Keep lines seen in most frames, spelled the way they were seen most
    often (ties -> highest OCR score)."""
    need = max(1, (len(frames_lines) + 1) // 2)
    groups = []  # each: {spelling: [count, best_score]}
    for lines in frames_lines:
        for text, score in lines:
            group = next((g for g in groups if similar(next(iter(g)), text)), None)
            if group is None:
                group = {}
                groups.append(group)
            entry = group.setdefault(text, [0, 0.0])
            entry[0] += 1
            entry[1] = max(entry[1], score)
    return [max(g, key=lambda t: tuple(g[t]))
            for g in groups if sum(c for c, _ in g.values()) >= need]
