"""Serial ingest and parser threads shared by the pressure mat and the racket IMU."""

from __future__ import annotations

import queue
import threading
from typing import Any, Callable, Optional

import serial

from bmcap.utils import sample_host_clock


def open_byte_stream(port: str, baud: int, timeout: float) -> Any:
    return serial.Serial(port, baud, timeout=timeout)


class SerialIngestThread(threading.Thread):
    def __init__(
        self,
        name: str,
        port: str,
        baud: int,
        out_q: queue.Queue,
        stop_event: threading.Event,
        on_open: Optional[Callable[[Any], None]] = None,
        read_chunk: int = 4096,
        timeout: float = 0.01,
        stats: Optional[dict] = None,
    ):
        super().__init__(daemon=True)
        self.name = name
        self.port = port
        self.baud = baud
        self.out_q = out_q
        self.stop_event = stop_event
        self.on_open = on_open
        self.read_chunk = read_chunk
        self.timeout = timeout
        self.stats = stats if stats is not None else {}
        self.ser: Optional[Any] = None

    def run(self) -> None:
        try:
            self.ser = open_byte_stream(self.port, self.baud, timeout=self.timeout)
            print(f"[{self.name}] Opened {self.port} @ {self.baud}")
            if self.on_open is not None:
                self.on_open(self.ser)
        except Exception as e:
            print(f"[{self.name}] Failed to open {self.port}: {e}")
            return

        try:
            while not self.stop_event.is_set():
                try:
                    n = self.ser.in_waiting
                    chunk = self.ser.read(min(self.read_chunk, n) if n > 0 else 1)
                except Exception as e:
                    print(f"[{self.name}] Read failed on {self.port}: {e}")
                    break
                if not chunk:
                    continue
                host_wall_ts_s, host_ts, _clock_span_s = sample_host_clock()
                item = (host_ts, host_wall_ts_s, chunk)
                try:
                    self.out_q.put_nowait(item)
                except queue.Full:
                    key = f"{self.name.lower()}_drop_chunks"
                    self.stats[key] = self.stats.get(key, 0) + 1
        finally:
            if self.ser and self.ser.is_open:
                self.ser.close()
            print(f"[{self.name}] Closed")


class ParserThread(threading.Thread):
    def __init__(
        self,
        name: str,
        in_q: queue.Queue,
        parser,
        on_frame: Callable,
        stop_event: threading.Event,
        stats: Optional[dict] = None,
    ):
        super().__init__(daemon=True)
        self.name = name
        self.in_q = in_q
        self.parser = parser
        self.on_frame = on_frame
        self.stop_event = stop_event
        self.stats = stats if stats is not None else {}

    def run(self) -> None:
        while not self.stop_event.is_set():
            try:
                ts, wall_ts, chunk = self.in_q.get(timeout=0.05)
            except queue.Empty:
                continue
            frames = self.parser.feed(chunk, host_ts=ts, host_wall_ts_s=wall_ts)
            if not frames:
                continue
            key = f"{self.name.lower()}_parsed_frames"
            self.stats[key] = self.stats.get(key, 0) + len(frames)
            for frame in frames:
                self.on_frame(frame)
