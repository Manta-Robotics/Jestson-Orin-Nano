"""用中央区域的局部推理复核整图中已出现的弱船体候选。"""

CROP_CONFIRM_CONFIDENCE = 0.72
TRACK_CROP_CONFIDENCE = 0.56
WEAK_VESSEL_CONFIDENCE = 0.18
ANCHOR_MAX_AGE_MS = 350


def _iou(a, b):
    iw = max(0., min(a[2], b[2]) - max(a[0], b[0]))
    ih = max(0., min(a[3], b[3]) - max(a[1], b[1]))
    intersection = iw * ih
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return intersection / union if union > 0 else 0.


def _crop_window(image, anchor=None):
    height, width = image.shape[:2]
    # 使用台架验证过的中心重叠区，在 640×360 时取 x=120:520，y=112:300。
    left, right = round(width * 120 / 640), round(width * 520 / 640)
    top, bottom = round(height * 112 / 360), round(height * 300 / 360)
    if anchor is not None:
        x1, y1, x2, y2 = anchor[0]
        if x2 - x1 <= width * .16 and y2 - y1 <= height * .25:
            crop_w, crop_h = round(width * .5), round(height * .5)
            left = max(0, min(width - crop_w, round((x1 + x2 - crop_w) / 2)))
            top = max(0, min(height - crop_h, round((y1 + y2 - crop_h) / 2)))
            return left, top, left + crop_w, top + crop_h
        if x1 < left + 10 or x2 > right - 10:
            span = right - left
            left = max(0, min(width - span, round((x1 + x2 - span) / 2)))
            right = left + span
        if y1 < top + 10 or y2 > bottom - 10:
            span = bottom - top
            top = max(0, min(height - span, round((y1 + y2 - span) / 2)))
            bottom = top + span
    return left, top, right, bottom


def confirm_vessel_crop(image, weak_candidates, detect_local, *, window=None,
                        min_confidence=CROP_CONFIRM_CONFIDENCE):
    """输入校正并转正的左目图，返回整图坐标。调用方另行核验同一帧的双目深度。"""
    left, top, right, bottom = window or _crop_window(image)
    anchors = [box for box, score in weak_candidates if score >= WEAK_VESSEL_CONFIDENCE
               and left <= box[0] < box[2] <= right and top <= box[1] < box[3] <= bottom]
    if not anchors:
        return None

    matches = []
    crop = image[top:bottom, left:right]
    for (x1, y1, x2, y2), confidence in detect_local(crop):
        if confidence < min_confidence:
            continue
        if not (2 <= x1 < x2 <= right - left - 2 and 2 <= y1 < y2 <= bottom - top - 2):
            continue
        box = [x1 + left, y1 + top, x2 + left, y2 + top]
        if any(_iou(box, anchor) >= .50 for anchor in anchors):
            matches.append((box, confidence))
    return matches[0] if len(matches) == 1 else None


def recent_vessel_anchor(measured, captured_at_ms):
    """仅使用有时效的测量框来选择当前帧的检测区域。"""
    if measured is None:
        return None
    measured_at_ms, candidate = measured
    return candidate if 0 < captured_at_ms - measured_at_ms <= ANCHOR_MAX_AGE_MS else None


def detect_vessel_frame(image, detect_full, detect_local, strong_confidence, *, anchor=None, prefer_crop=False):
    """跟踪时优先复核当前局部图。整图扫描负责定位新目标，并定期刷新全局视野。"""
    window = _crop_window(image, anchor)
    local_rows = None

    def local_once(cropped_image):
        nonlocal local_rows
        if local_rows is None:
            local_rows = list(detect_local(cropped_image))
        return local_rows

    if prefer_crop and anchor is not None:
        refined = confirm_vessel_crop(image, [anchor], local_once, window=window)
        if refined is not None:
            return refined, True

    whole = list(detect_full(image))
    primary = max((c for c in whole if c[1] >= strong_confidence), key=lambda c: c[1], default=None)
    if primary is not None:
        return primary, False
    if anchor is None:
        # 新目标由当前整图候选决定缩放位置，整图和局部仍需相互吻合。
        window = _crop_window(image, max(whole, key=lambda c: c[1], default=None))
        refined = confirm_vessel_crop(image, whole, local_once, window=window, min_confidence=strong_confidence)
        return refined, refined is not None
    # 较弱的局部框必须同时与已测目标和同一当前整图的候选框关联。
    corroborated = [candidate for candidate in whole if _iou(candidate[0], anchor[0]) >= .50]
    refined = confirm_vessel_crop(image, corroborated, local_once, window=window,
                                  min_confidence=TRACK_CROP_CONFIDENCE)
    if refined is None:
        refined = confirm_vessel_crop(image, [anchor], local_once, window=window)
    return refined, refined is not None
