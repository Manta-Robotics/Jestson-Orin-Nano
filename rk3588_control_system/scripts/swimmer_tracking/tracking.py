"""Measured swimmer/head ByteTrack stages, independent of the detector backend.

Each camera owns a stage and feeds consecutive processed frames starting at zero.
Predicted aims are diagnostic output; they are not current head observations.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .selection import RevisedSelector, associate_heads, center


def _observed_tracker_type(base):
    # Defer Ultralytics/Torch loading until TrackingStage is constructed.
    class ObservedByteTracker(base):
        """Preserve detection indices across ByteTrack high/low score splits."""

        def init_track(self, results, img=None):
            tracks = super().init_track(results, img)
            for track, index in zip(tracks, results.id, strict=True):
                track.idx = int(index)
            return tracks

    return ObservedByteTracker


class HeadOutput:
    """Delivered head identity policy with separately marked short prediction."""

    def __init__(self):
        self.selector = RevisedSelector(reassociate=True)
        self.history = []
        self.last_id = None
        self.last_observed = -999

    def update(self, frame_index, swimmers, high_heads, low_heads):
        pairs = associate_heads(swimmers, high_heads)
        chosen = self.selector.choose_revised(frame_index, high_heads, low_heads, pairs)
        selected = None
        aim = None
        state = 'lost'
        kind = None
        if chosen:
            _, selected = chosen
            aim = center(selected['filtered_box'])
            if selected['id'] != self.last_id:
                self.history = []
            self.history.append((frame_index, aim.copy()))
            self.history = self.history[-2:]
            self.last_id = selected['id']
            self.last_observed = frame_index
            state = 'observed'
            kind = 'high' if selected['confidence'] >= .25 else 'low'
        elif len(self.history) == 2 and 0 < frame_index - self.last_observed <= 3:
            f0, p0 = self.history[0]
            f1, p1 = self.history[1]
            aim = p1 + (p1-p0) / max(1, f1-f0) * (frame_index-f1)
            state = 'predicted'
        return dict(selected_head=selected, state=state, target_id=self.last_id,
                    aim_xy=aim.tolist() if aim is not None else None,
                    observation_kind=kind)


class TrackingStage:
    """Consume current [x1,y1,x2,y2,confidence,class] rows, including empty frames."""

    def __init__(self):
        import ultralytics
        if ultralytics.__version__ != '8.4.59':
            raise RuntimeError('This tracker requires ultralytics==8.4.59 (ByteTrack API is version-specific).')
        import lap  # Fail before tracker imports can attempt automatic installation.
        import yaml
        from ultralytics.engine.results import Boxes
        from ultralytics.trackers.byte_tracker import BYTETracker

        config = Path(__file__).resolve().parents[2] / 'models/swimmer_head_v2/bytetrack.yaml'
        settings = yaml.safe_load(config.read_text(encoding='utf-8'))
        self.settings = settings
        self.boxes_type = Boxes
        tracker_type = _observed_tracker_type(BYTETracker)
        self.trackers = [tracker_type(SimpleNamespace(**settings)) for _ in range(2)]
        self.output = HeadOutput()
        self.next_frame = 0

    def _tracks(self, detections, cls, frame):
        subset = detections[detections[:, 5] == cls]
        # Seven-column Boxes interprets column 4 as an external detection index.
        indexed = np.column_stack((subset[:, :4], np.arange(len(subset), dtype=np.float32), subset[:, 4:6])).astype(np.float32)
        result = self.trackers[cls].update(self.boxes_type(indexed, frame.shape[:2]), frame)
        tracks = []
        for row in result:
            index = int(row[-1])
            if not 0 <= index < len(subset):
                raise RuntimeError('ByteTrack detection-index contract changed')
            tracks.append(dict(id=int(row[4]), box=subset[index, :4].tolist(),
                               filtered_box=row[:4].tolist(), confidence=float(subset[index, 4])))
        return tracks

    def update(self, detections, frame, frame_index):
        if frame_index != self.next_frame:
            raise ValueError('Feed every frame in order starting at 0; create a new pipeline for each video.')
        self.next_frame += 1
        detections = np.asarray(detections, dtype=np.float32).reshape(-1, 6)
        swimmers = self._tracks(detections, 0, frame)
        all_heads = self._tracks(detections, 1, frame)
        high = [h for h in all_heads if h['confidence'] >= .25]
        low = [h for h in all_heads if h['confidence'] < .25]
        row = dict(frame=frame_index, detections=detections.tolist(), swimmers=swimmers,
                   tracked_heads=high, low_confidence_head_tracks=low)
        row.update(self.output.update(frame_index, swimmers, high, low))
        return row
