"""Record measured Nova 5 and CTAG samples and generate one held replay."""

import json
import math
from pathlib import Path
from threading import Thread
import time

from .dashboard import PERIOD
from .guard import MotionStop, check_positions
from .mapping import MENU, RB, VIEW


def difference(a, b):
    """Return the largest unwrapped joint error in radians."""
    return max(abs(x-y) for x, y in zip(a, b))


def blend(a, b, fraction):
    """Interpolate recorded joint coordinates without changing winding."""
    return tuple(x + fraction*(y-x) for x, y in zip(a, b))


def grip_ready(report):
    """Require a current authorized serial report, including after a torque stop."""
    return bool(report.get("control") and report.get("feedback") and not report.get("fault")
                and report["state"] not in ("offline", "alarm", "stale"))


class Take:
    """Read measured positions from both compact and legacy recordings."""

    def __init__(self, data, limits):
        """Validate the ordered samples and discard legacy command metadata."""
        self.samples = []
        for row in data["samples"]:
            stamp, angles, position = row[:3]
            ordered = stamp > self.samples[-1][0] if self.samples else stamp == 0
            if (not math.isfinite(stamp) or not ordered
                    or type(position) is not int or not 0 <= position <= 12000):
                raise ValueError("Invalid recorded position or timestamp.")
            check_positions(angles, limits)
            self.samples.append((stamp, tuple(angles), position))
        if len(self.samples) < 2:
            raise ValueError("Incomplete recording.")


class Replay:
    """Restore the empty tool, return to the start and stream measured samples."""

    def __init__(self, take, angles, now, speed):
        """Plan a smooth approach using the shared arm speed setting."""
        self.take = take
        self.origin = self.goal = tuple(angles)
        self.phase = "RESTORE GRIP"
        _, start, self.target = take.samples[0]
        self.return_time = max(PERIOD, 1.5*difference(self.origin, start)/speed)
        self.last = now - PERIOD
        self.elapsed = 0.
        self.index = 0
        self.done = False

    def _grip_finished(self, report):
        """Check only the initial and final openings for arrival or closing contact."""
        grip = report["feedback"]
        settled = not grip["speed"] and report["target"] is None
        opening = (self.target < grip["position"] if report["direction"] == "min"
                   else self.target > grip["position"])
        # A completed command remains complete when the resting encoder drifts.
        return settled and (report.get("reached_target") == self.target
                            or grip["position"] == self.target
                            or (report["state"] == "torque_stop" and not opening))

    def step(self, now, report):
        """Advance measured targets on the recording clock, independent of intermediate arrivals."""
        if not grip_ready(report):
            raise MotionStop("REPLAY GRIP")
        if now-self.last < PERIOD:
            return None
        samples = self.take.samples
        if self.phase == "RESTORE GRIP":
            if not self._grip_finished(report):
                return None
            self.phase = "RETURN START"
        interval = now-self.last
        self.last = now
        if self.phase == "RETURN START":
            self.elapsed = min(self.return_time, self.elapsed+PERIOD)
            u = self.elapsed / self.return_time
            self.goal = blend(self.origin, self.take.samples[0][1], u*u*(3.-2.*u))
            if self.elapsed == self.return_time:
                self.phase, self.elapsed = "REPLAY", 0.
            return self.goal

        if self.index == len(samples)-1:
            self.done = self._grip_finished(report)
            return None if self.done else self.goal
        stamp, goal, target = samples[self.index+1]
        # Advance one recorded point at a time even after a delayed tick.
        self.elapsed += interval
        if self.elapsed >= stamp:
            self.index += 1
            self.goal, self.target = goal, target
        return self.goal


class Recorder:
    """Keep the newest complete take available across service restarts."""

    def __init__(self, limits, log, directory=Path("results/teleoperation")):
        """Read the last saved take without connecting to any device."""
        self.directory, self.limits, self.log = Path(directory), limits, log
        self.data = self.latest = self.play = self.action = None
        self.saving = self.armed = self.rb_held = False
        self.sequence = 0
        try:
            # An embedded host can boot with its wall clock set back.
            paths = {int(p.stem[6:]): p for p in self.directory.glob("nova5-*.json")
                     if p.stem[6:].isascii() and p.stem[6:].isdigit()}
            if paths:
                self.sequence = max(paths)
                path = paths[self.sequence]
                self.latest = Take(json.loads(path.read_text()), limits)
                log.info(f"Loaded recording {path}.")
        except (OSError, ValueError, KeyError, TypeError, RuntimeError, IndexError, OverflowError) as error:
            log.warning(f"Cannot load recording: {error}")

    def buttons(self, axes, buttons, idle, *, teaching=False):
        """Consume View once and allow recording but never playback during backdrive."""
        pressed = {i for i, down in enumerate(buttons) if down}
        was_held = self.rb_held
        self.rb_held = RB in pressed
        if VIEW not in pressed and RB not in pressed:
            self.armed = True
        elif self.armed and not self.saving and max(map(abs, axes[4:])) <= .1:
            if idle and ((pressed == {MENU, VIEW} and self.data is None)
                         or (pressed == {VIEW} and self.data)):
                self.action = "record"
            elif not teaching and RB in pressed and VIEW in pressed and was_held and self.data is None:
                self.action = "play"
        if VIEW in pressed:
            self.armed = False

    def cancel(self):
        """Discard interrupted work and require a released gesture before replay."""
        if self.data is not None or self.play:
            self.log.warning("Recording or playback interrupted.")
        self.play = self.data = self.action = None
        self.armed = self.rb_held = False

    def _save(self, data):
        """Publish only a complete validated file, outside the control loop."""
        self.sequence = max(self.sequence + 1, time.time_ns())
        path = self.directory / f"nova5-{self.sequence}.json"
        tmp = path.with_suffix(".tmp")
        try:
            take = Take(data, self.limits)
            self.directory.mkdir(parents=True, exist_ok=True)
            with tmp.open("x") as file:
                json.dump(data, file, allow_nan=False, separators=(",", ":"))
            tmp.replace(path)
            self.latest = take
            self.log.info(f"Saved {path} ({take.samples[-1][0]:.2f} seconds).")
        except (OSError, ValueError, RuntimeError) as error:
            self.log.error(f"Recording not saved: {error}")
        finally:
            self.saving = False
            tmp.unlink(missing_ok=True)

    def update(self, now, frame, report, speed, idle):
        """Consume one button edge and sample measured feedback on the same clock."""
        action, self.action = self.action, None
        if self.play or not (action or self.data):
            return
        if (not report.get("feedback") or report.get("fault") not in ("", "pad_gap")
                or report.get("state") in ("alarm", "disabled", "homing", "range", "profile")
                or (not self.data and not grip_ready(report))):
            self.cancel()
            self.log.warning("Recording requires live gripper feedback.")
            return
        grip = report["feedback"]
        if action == "record" and (not idle or not grip_ready(report) or grip["speed"] or report["target"] is not None):
            self.log.warning("Release controls and stop both devices first.")
            action = None
        if action == "play":
            if self.latest:
                self.play = Replay(self.latest, frame.position, now, speed)
                self.log.info("Restoring initial gripper position.")
            else:
                self.log.warning("No saved recording.")
            return
        if action == "record" and self.data is None:
            self.data = dict(samples=[])
            self.start = now
            self.log.info("Recording measured arm and gripper positions.")
            action = None
        if not self.data:
            return
        samples = self.data["samples"]
        stamp = now-self.start
        if not samples or stamp-samples[-1][0] >= PERIOD or action:
            samples.append((stamp, tuple(frame.position), grip["position"]))
        if action == "record":
            data, self.data = self.data, None
            self.saving = True
            Thread(target=self._save, args=(data,), daemon=False).start()
