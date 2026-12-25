"""Bridge validated arm input to one independent USB gripper serial owner."""

from threading import Event, Thread
import time

from .mapping import LB


class LinkedGripper:
    """Keep blocking SDK calls outside the arm loop and never queue a movement."""

    def __init__(self, session):
        """Initialize a closed write gate, even if the arm was enabled externally."""
        self.session = session
        self.pending = None
        self.seen = None
        self.epoch = self.processed = self.inhibited = 0
        self.closed = Event()
        self.thread = Thread(target=self._run, name="ctag-serial")
        self.report = None

    def start(self):
        """Begin polling the serial device without granting write permission."""
        self.thread.start()

    def inhibit(self):
        """Invalidate any ongoing gesture even if a new sample arrives before polling."""
        if self.pending is not None:
            self.epoch += 1
            self.inhibited = self.epoch
            self.pending = None

    def submit(self, stamp, lb, lt, rt, endpoint=None):
        """Replace the last validated arm sample and preserve missed release edges."""
        if self.session.direction == "observe" or stamp is None:
            self.inhibit()
            return
        previous = self.pending
        if previous and stamp <= previous[1]:
            return
        if previous:
            _, _, held, left, right, _ = previous
            if (held and not lb) or (left >= .6 > lt) or (right >= .6 > rt):
                self.epoch += 1
        self.pending = (self.epoch, stamp, lb, lt, rt, endpoint)

    def _poll(self):
        """Apply one fresh input, then read feedback even when the arm is unavailable."""
        s = self.session
        sample = self.pending
        if sample is None:
            if s.control:
                s.revoke()
        elif sample is not self.seen:
            self.seen = sample
            epoch, stamp, lb, lt, rt, endpoint = sample
            if epoch != self.processed:
                interrupted = self.processed < self.inhibited
                self.processed = epoch
                if interrupted or (s.target is not None and lb and max(lt, rt) >= .6):
                    # A release may have occurred during a blocking SDK transaction.
                    # Never interpret a new pull as a continuation of the old move.
                    s.revoke()
            if sample is self.pending and endpoint is not None and lb:
                s.follow(stamp, endpoint)
            elif sample is self.pending:
                buttons = [0] * 15
                buttons[LB] = int(lb)
                s.receive((0., 0., 0., 0., lt, rt), buttons, stamp, linked=True)
        s.observe()
        self.report = time.monotonic(), s.snapshot()

    def _run(self):
        """Release the device on shutdown or an unexpected serial worker error."""
        try:
            while not self.closed.wait(.005):
                self._poll()
        finally:
            self.report = None
            self.session.close()

    def close(self):
        """Stop the worker after the arm has begun its own shutdown."""
        self.inhibit()
        self.closed.set()
        self.thread.join()

    def status(self):
        """Keep the last serial result during replay until the next read or a link fault."""
        report = self.report
        pending = self.pending
        replay = pending is not None and pending[5] is not None and pending[2]
        if not report or (not replay and time.monotonic()-report[0] > .3):
            return {"state": "stale"}
        return report[1]
