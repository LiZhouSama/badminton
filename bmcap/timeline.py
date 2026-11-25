"""Host-time timeline buffers used to align sources that arrive at different rates."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any, Deque, Optional

import numpy as np


@dataclass
class TimelineItem:
    host_ts: float
    host_wall_ts_s: float
    data: Any


class TimelineBuffer:
    def __init__(self, maxlen: int) -> None:
        self.items: Deque[TimelineItem] = deque(maxlen=max(1, maxlen))

    def append(self, item: TimelineItem) -> None:
        if not np.isfinite(item.host_ts):
            return
        self.items.append(item)

    def latest(self) -> Optional[TimelineItem]:
        return self.items[-1] if self.items else None

    def sample_at_or_before(self, target_ts: float) -> Optional[TimelineItem]:
        if not self.items:
            return None
        for item in reversed(self.items):
            if item.host_ts <= target_ts:
                return item
        return self.items[0]


def source_lag_text(sample: Optional[TimelineItem], target_ts: float) -> str:
    if sample is None:
        return "none"
    return f"{(sample.host_ts - target_ts) * 1000.0:+.1f}ms"
