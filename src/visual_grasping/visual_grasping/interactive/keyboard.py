"""Bind interactive commands only to the current MuJoCo X11 client window."""

import time

from Xlib import X, XK, Xatom, display, error


def panel_geometry(screen, *, right):
    """Return one side of a wide desktop, leaving room for window decorations."""
    width, height = screen.width_in_pixels, screen.height_in_pixels
    if width < 1280 or height < 720:
        return {}
    split = int(width * 0.44)
    return dict(x=split + 8 if right else 8, y=60, height=height - 110,
                width=(width - split if right else split) - 20)


class WindowKeys:
    """Own four passive X11 shortcuts for a single simulator process."""

    def __init__(self, pid, tile):
        """Connect to the desktop without registering any global shortcuts."""
        self.display = display.Display()
        self.pid = pid
        self.tile = tile
        self.window = None
        self.retry_after = 0.0
        self.last_press = {}
        self.commands = {
            self.display.keysym_to_keycode(XK.string_to_keysym(key)): name
            for key, name in (("g", "grasp"), ("p", "preview"), ("r", "reset"), ("n", "next"))
        }

    def _bind(self):
        """Find a mapped MuJoCo window by PID even when a window manager reparents it."""
        root = self.display.screen().root
        pid_atom = self.display.intern_atom("_NET_WM_PID")
        clients = root.get_full_property(self.display.intern_atom("_NET_CLIENT_LIST"), Xatom.WINDOW)
        windows = ([self.display.create_resource_object("window", wid) for wid in clients.value]
                   if clients else root.query_tree().children)
        for window in windows:
            try:
                pid = window.get_full_property(pid_atom, Xatom.CARDINAL)
                if not pid or pid.value[0] != self.pid or window.get_attributes().map_state != X.IsViewable:
                    continue
                if "MuJoCo" not in (window.get_wm_class() or ()):
                    continue
                window.change_attributes(event_mask=X.StructureNotifyMask)
                if self.tile:
                    geometry = panel_geometry(self.display.screen(), right=False)
                    if geometry:
                        window.configure(**geometry)
                for code in self.commands:
                    for locks in (0, X.LockMask, X.Mod2Mask, X.Mod2Mask | X.LockMask):
                        window.grab_key(code, X.ControlMask | locks, False,
                                        X.GrabModeAsync, X.GrabModeAsync)
                self.display.sync()
                self.window = window
                return
            except error.BadWindow:
                continue

    def poll(self):
        """Yield debounced commands only while the matching window has focus."""
        now = time.monotonic()
        if self.window is None and now >= self.retry_after:
            self.retry_after = now + 0.5
            self._bind()
        while self.display.pending_events():
            event = self.display.next_event()
            if event.type == X.DestroyNotify:
                self.window = None
            if event.type != X.KeyPress or event.detail not in self.commands:
                continue
            # Repeated X11 key presses renew the debounce interval while held.
            previous = self.last_press.get(event.detail, -1000)
            self.last_press[event.detail] = event.time
            if (event.time - previous > 650 and self.window is not None
                    and self.display.get_input_focus().focus == self.window):
                yield self.commands[event.detail]

    def close(self):
        """Release the window-specific grabs by closing this X connection."""
        self.display.close()
