"""Queue and review local motor panel trials without blocking telemetry."""

from abc import ABC, abstractmethod
from contextlib import closing, contextmanager
from datetime import datetime, timezone
from queue import Empty, Full, Queue
import re
import secrets
import sqlite3
from threading import RLock, Thread
from time import monotonic_ns


TRIAL_NAME = re.compile(r"trial_[0-9]{8}_[0-9]{6}_[a-f0-9]{8}")


class TrialWriter(ABC):
    """Write one trial in the background and serialize queue closure with producers."""

    def __init__(self, root, note):
        """Begin a unique trial without opening any file in the producer thread."""
        if not isinstance(note, str) or len(note) > 240:
            raise ValueError("Expected a trial note of at most 240 characters.")
        note.encode("utf-8")
        self.origin = monotonic_ns()
        self.started = datetime.now(timezone.utc)
        self.name = self.started.strftime("trial_%Y%m%d_%H%M%S_") + secrets.token_hex(4)
        self.path = root / (self.name + ".sqlite3")
        self.note = note.strip()
        self.queue = Queue(maxsize=4096)
        self.queue_lock = RLock()
        self.end = self.outcome = self.error = None
        self.max_gap = 0
        self.ready = self.done = False
        self.worker = Thread(target=self._write, name="d1-trial-writer", daemon=True)
        self.worker.start()

    @property
    def active(self):
        """Return whether the producer can submit more samples."""
        return self.end is None and not self.done

    def snapshot(self):
        """Report writer progress without touching SQLite or waiting for a flush."""
        if self.done:
            phase = "error" if self.error else "saved"
        elif self.end is not None:
            phase = "saving"
        else:
            phase = "recording" if self.ready else "starting"
        return dict(name=self.name, phase=phase, error=self.error, outcome=self.outcome,
                    seconds=round(((self.end or monotonic_ns()) - self.origin) / 1e9, 1),
                    gapMs=round(self.max_gap / 1e6, 2))

    def _put(self, event, data, stamp=None):
        """Never wait on storage in a sampling loop, even when the disk falls behind."""
        stamp = stamp if stamp is not None else monotonic_ns()
        with self.queue_lock:
            if not self.active or stamp < self.origin:
                return
            try:
                self.queue.put_nowait((stamp - self.origin, event, data))
            except Full:
                self.error = "overflow"
                self.stop("overflow")

    def stop(self, outcome):
        """Seal the input queue and let the writer drain it asynchronously."""
        with self.queue_lock:
            if self.active:
                self.outcome = outcome
                self.end = monotonic_ns()

    def _write(self):
        """Commit partial progress regularly and leave failed trials visibly incomplete."""
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.touch(mode=0o600, exist_ok=False)
            with closing(sqlite3.connect(self.path)) as db:
                self._initialize(db)
                db.commit()
                self.ready = True
                next_commit = monotonic_ns() + 250_000_000
                while True:
                    try:
                        record = self.queue.get(timeout=0.05)
                    except Empty:
                        if self.end is not None and self.queue.empty():
                            break
                    else:
                        self._record(db, *record)
                    if monotonic_ns() >= next_commit:
                        db.commit()
                        next_commit = monotonic_ns() + 250_000_000
                self._finalize(db, self.end - self.origin)
                db.commit()
        except (OSError, sqlite3.Error, ValueError, OverflowError, TypeError, LookupError):
            self.error = "storage"
            self.stop("storage")
        finally:
            self.done = True

    @abstractmethod
    def _initialize(self, db):
        """Create the schema and record an incomplete trial until finalization."""

    @abstractmethod
    def _record(self, db, t, event, data):
        """Persist one queued event at a relative monotonic timestamp in ns."""

    @abstractmethod
    def _finalize(self, db, duration):
        """Complete the trial after the producer has stopped and the queue is empty."""


def trial_names(root, writing):
    """Return local trial IDs, excluding an open writer and symbolic links."""
    return {"names": sorted((p.stem for p in root.glob("trial_*.sqlite3")
                             if TRIAL_NAME.fullmatch(p.stem) and p.stem != writing
                             and p.is_file() and not p.is_symlink()), reverse=True)}


@contextmanager
def open_trial(root, name, writing):
    """Open a completed local experiment read-only without accepting arbitrary paths."""
    if not isinstance(name, str) or not TRIAL_NAME.fullmatch(name) or name == writing:
        raise ValueError("Invalid trial selection.")
    path = root / (name + ".sqlite3")
    if not path.is_file() or path.is_symlink():
        raise ValueError("Unknown trial.")
    try:
        with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as db:
            db.execute("PRAGMA trusted_schema = OFF")
            db.row_factory = sqlite3.Row
            yield db
    except sqlite3.Error as exc:
        raise ValueError("Cannot read the selected trial.") from exc
