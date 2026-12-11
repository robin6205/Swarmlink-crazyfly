"""Record keyboard flight commands, Vicon poses and onboard estimates to CSV."""

import csv
from datetime import datetime, timezone
from pathlib import Path
from queue import SimpleQueue
from tempfile import NamedTemporaryFile
from threading import Thread
import time


class FlightLog:
    def __init__(self, directory='flight_logs'):
        folder = Path(directory).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        self.start = time.monotonic()
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        self.file = NamedTemporaryFile(mode='w', newline='', encoding='utf-8', dir=folder,
                                       prefix=f'cf14-{stamp}-', suffix='.csv', delete=False)
        self.path = Path(self.file.name)
        self.rows = SimpleQueue()
        self.error = None
        self.worker = Thread(target=self.write, name='cf14-flight-log', daemon=True)

    def __enter__(self):
        self.worker.start()
        print(f'Flight log: {self.path}', flush=True)
        return self

    def __exit__(self, _, error, __):
        if error is not None:
            self.event(str(error) or type(error).__name__)
        self.rows.put(None)
        self.worker.join(timeout=2.0)
        if self.error is not None or self.worker.is_alive():
            print(f'Flight log may be incomplete: {self.error or self.path}', flush=True)

    def write(self):
        try:
            with self.file:
                writer = csv.writer(self.file)
                writer.writerow(('seconds', 'source', 'aircraft', 'x_m', 'y_m', 'z_m', 'yaw_deg', 'detail'))
                last_flush = time.monotonic()
                while (row := self.rows.get()) is not None:
                    writer.writerow(row)
                    now = time.monotonic()
                    if now - last_flush >= 0.25:
                        self.file.flush()
                        last_flush = now
        except OSError as exc:
            self.error = exc

    def record(self, source, aircraft='', xyz=('', '', ''), yaw='', detail='', stamp=None):
        if self.error is None:
            elapsed = (time.monotonic() if stamp is None else stamp) - self.start
            self.rows.put((f'{elapsed:.4f}', source, aircraft, *xyz, yaw, detail))

    def event(self, detail):
        self.record('event', detail=detail)
