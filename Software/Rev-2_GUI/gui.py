
import queue
import sys
import threading
import tkinter as tk
from tkinter import messagebox

import profiles
from controller import ArrayController

# ------------------------------------------------------------------ #
#  Display settings  (nominal datasheet values; previews only)
# ------------------------------------------------------------------ #

PHASE_MAX = 63            # MAPS-010164: 6-bit code
ATTN_MAX = 127            # RFSA3713: 7-bit code
PHASE_STEP_DEG = 5.625    # MAPS-010164 nominal step
ATTN_STEP_DB = 0.25       # RFSA3713 nominal step (datasheet); controller print still uses 0.254
CONSOLE_MAX_LINES = 2000  # Oldest console lines are dropped beyond this
POLL_MS = 50              # How often the GUI checks for worker events
SHUTDOWN_WARN_MS = 3000   # Show "shutdown pending" if close takes longer than this

# Controller methods the GUI may call, with argument names for the console log
COMMANDS = {
    "connect": (),
    "close": (),
    "power_on": (),
    "power_off": (),
    "amps_on": (),
    "amps_off": (),
    "send_phase": ("channel", "val"),
    "send_attn": ("channel", "val"),
}

# Controller guard messages raised before any hardware write
REJECTION_MESSAGES = (
    "Connect to the FT232H first.",
    "Call power_on() before",
)

# Per-column settings for the two kinds of channel control
KINDS = {
    "phase": {"title": "Phase Shifters", "name": "Phase",
              "max": PHASE_MAX, "method": "send_phase"},
    "attn": {"title": "Attenuators", "name": "Attenuation",
             "max": ATTN_MAX, "method": "send_attn"},
}


def format_call(name, args):
    """Format a command for the console, e.g. send_phase(channel=0, val=16)."""
    parts = [f"{key}={value}" for key, value in zip(COMMANDS[name], args)]
    return f"{name}({', '.join(parts)})"


def describe_error(error):
    """Error type and message, plus any notes added by the controller."""
    lines = [f"{type(error).__name__}: {error}"]
    lines += getattr(error, "__notes__", [])
    return "\n".join(lines)


def is_rejection(error):
    """True if the controller refused the command before touching hardware."""
    if isinstance(error, ValueError):
        return True
    return isinstance(error, RuntimeError) and str(error).startswith(REJECTION_MESSAGES)


def format_value(kind, code):
    """Nominal phase or attenuation for a code (datasheet step, not measured)."""
    if kind == "phase":
        return f"{code * PHASE_STEP_DEG:.2f}°"
    return f"{code * ATTN_STEP_DB:.2f} dB"


# ------------------------------------------------------------------ #
#  Console output forwarding
# ------------------------------------------------------------------ #

class StreamForwarder:
    """
    Stand-in for sys.stdout / sys.stderr.
    Text still reaches the original terminal and is also queued for the
    console. Pieces of one print() are inserted as they arrive, so partial
    writes join up naturally.
    """

    def __init__(self, original, events, tag):
        self.original = original  # None under pythonw (no terminal)
        self.events = events
        self.tag = tag

    def write(self, text):
        if self.original is not None:
            self.original.write(text)
        if text:
            self.events.put(("output", self.tag, text))
        return len(text)

    def flush(self):
        if self.original is not None:
            self.original.flush()

    def __getattr__(self, name):
        # Anything else (encoding, isatty, ...) comes from the original stream
        return getattr(self.original, name)


# ------------------------------------------------------------------ #
#  Hardware worker  (the only code that calls the controller)
# ------------------------------------------------------------------ #

class HardwareWorker:
    """
    One background thread that owns the ArrayController and runs commands
    one at a time, in order. Results and errors go back through the event
    queue; this thread never touches Tk widgets.
    """

    def __init__(self, events):
        self.events = events
        self.commands = queue.Queue()
        self.ctrl = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, name, *args):
        """Queue one controller command."""
        if name not in COMMANDS:
            raise ValueError(f"Unknown command: {name}")
        self.commands.put((name, args))

    def stop(self):
        """Finish queued commands, then end the thread."""
        self.commands.put(None)

    def _run(self):
        while True:
            item = self.commands.get()
            if item is None:
                break
            name, args = item
            try:
                self._execute(name, args)
            except Exception as e:
                self.events.put(("error", name, args, e))
            else:
                self.events.put(("done", name, args))
        self.events.put(("stopped",))

    def _execute(self, name, args):
        if name == "connect":
            if self.ctrl is None:
                ctrl = ArrayController()
                ctrl.connect()  # Cleans up after itself if it fails
                self.ctrl = ctrl
            return
        if name == "close":
            # Drop the controller even if close() fails; its state is unknown
            ctrl, self.ctrl = self.ctrl, None
            if ctrl is not None:
                ctrl.close()
            return
        if self.ctrl is None:
            raise RuntimeError("Connect to the FT232H first.")
        getattr(self.ctrl, name)(*args)


class PhasedArrayGUI:
    """
    Frontend GUI for the phased array's controller
    Widgets only collect input and show results; all hardware calls run
    in HardwareWorker, one at a time.
    """

    def __init__(self, root):
        self.root = root
        self.root.title("Phased Array Controller")

        # State as last reported by the worker (None = unknown)
        self.link = "disconnected"   # "disconnected", "connected" or "fault"
        self.rails_on = None         # Last completed VON/VOFF request
        self.amps_on_state = None    # Last completed PON/POFF request
        self.busy = False            # A command is running in the worker
        self.closing = False
        self.destroyed = False
        self.shutdown_error = None

        self.channels = {
            "phase": sorted(profiles.PS_MUX),
            "attn": sorted(profiles.ATTN_MUX),
        }

        # Edited input values; nothing is sent until an Apply button is clicked
        self.input_vars = {
            kind: {ch: tk.StringVar(value="0") for ch in chans}
            for kind, chans in self.channels.items()
        }

        # Last values the controller completed sending (None = unknown)
        self.last_sent = {
            kind: {ch: None for ch in chans}
            for kind, chans in self.channels.items()
        }

        self.events = queue.Queue()
        self.create_gui()

        # Forward prints (including the controller's) to the console and terminal
        self.orig_stdout, self.orig_stderr = sys.stdout, sys.stderr
        sys.stdout = StreamForwarder(self.orig_stdout, self.events, "out")
        sys.stderr = StreamForwarder(self.orig_stderr, self.events, "err")

        self.worker = HardwareWorker(self.events)

        self.root.protocol("WM_DELETE_WINDOW", self.close)  # X button runs shutdown
        self.refresh_controls()
        self.root.after(POLL_MS, self.poll_events)

    # ------------------------------------------------------------------ #
    #  Window layout
    # ------------------------------------------------------------------ #

    def create_gui(self):
        """Build all widgets. No hardware is touched here."""
        # Draggable split: controls on top, console below
        panes = tk.PanedWindow(self.root, orient="vertical", sashrelief="raised")
        panes.pack(fill="both", expand=True)

        top = tk.Frame(panes)
        bottom = tk.Frame(panes)
        panes.add(top)
        panes.add(bottom, minsize=120, stretch="always")

        # Connection
        tk.Label(top, text="Connection",
                 font=("Arial", 12, "bold")).pack(pady=(15, 5))

        conn_row = tk.Frame(top)
        conn_row.pack()

        self.connect_btn = tk.Button(conn_row, text="Connect to FT232H",
                                     command=lambda: self.submit("connect"))
        self.connect_btn.grid(row=0, column=0, padx=5)

        self.disconnect_btn = tk.Button(conn_row, text="Disconnect",
                                        command=lambda: self.submit("close"))
        self.disconnect_btn.grid(row=0, column=1, padx=5)

        # Status dot: grey = not connected, green = connected, red = failure or unknown state
        status_row = tk.Frame(top)
        status_row.pack(pady=5)

        self.status_dot = tk.Label(status_row, text="●", fg="grey")
        self.status_dot.pack(side="left")

        self.status = tk.Label(status_row, text="Not connected")
        self.status.pack(side="left")

        # Power controls
        tk.Label(top, text="Power",
                 font=("Arial", 12, "bold")).pack(pady=(15, 5))

        power = tk.Frame(top)
        power.pack()

        self.von_btn = tk.Button(power, text="VON", width=10,
                                 command=lambda: self.submit("power_on"))
        self.von_btn.grid(row=0, column=0, padx=5)

        self.voff_btn = tk.Button(power, text="VOFF", width=10,
                                  command=lambda: self.submit("power_off"))
        self.voff_btn.grid(row=0, column=1, padx=5)

        self.pon_btn = tk.Button(power, text="PON", width=10,
                                 command=lambda: self.submit("amps_on"))
        self.pon_btn.grid(row=0, column=2, padx=5)

        self.poff_btn = tk.Button(power, text="POFF", width=10,
                                  command=lambda: self.submit("amps_off"))
        self.poff_btn.grid(row=0, column=3, padx=5)

        # Last completed requests, not measured rail or amplifier state
        self.power_state = tk.Label(top, text="")
        self.power_state.pack(pady=(5, 0))

        # Channel controls: phase (left) and attenuation (right) side by side
        channels = tk.Frame(top)
        channels.pack(pady=(15, 0))

        self.preview_labels = {}
        self.last_labels = {}
        self.apply_buttons = []

        for column, kind in enumerate(KINDS):
            col = tk.Frame(channels)
            col.grid(row=0, column=column, padx=15, sticky="n")
            self.build_channel_column(col, kind)

        # Exit button
        self.exit_btn = tk.Button(top, text="Exit", width=12, command=self.close)
        self.exit_btn.pack(pady=12)

        # Console
        header = tk.Frame(bottom)
        header.pack(fill="x")

        tk.Label(header, text="Console",
                 font=("Arial", 12, "bold")).pack(side="left", padx=5)
        tk.Button(header, text="Clear",
                  command=self.clear_console).pack(side="right", padx=5)
        tk.Button(header, text="Copy",
                  command=self.copy_console).pack(side="right")

        body = tk.Frame(bottom)
        body.pack(fill="both", expand=True)

        scroll = tk.Scrollbar(body)
        scroll.pack(side="right", fill="y")

        self.console = tk.Text(body, height=12, wrap="word", state="disabled",
                               font="TkFixedFont", yscrollcommand=scroll.set)
        self.console.pack(side="left", fill="both", expand=True)
        scroll.config(command=self.console.yview)

        self.console.tag_configure("cmd", foreground="navy")
        self.console.tag_configure("ok", foreground="dark green")
        self.console.tag_configure("err", foreground="firebrick")

    def build_channel_column(self, parent, kind):
        """One column of channel rows: code input, preview, Apply, last sent."""
        spec = KINDS[kind]

        tk.Label(parent, text=spec["title"],
                 font=("Arial", 12, "bold")).pack(pady=(0, 5))

        frame = tk.Frame(parent)
        frame.pack()

        headings = ["Channel", f"Code (0-{spec['max']})", "Nominal", "", "Last sent"]
        for column, text in enumerate(headings):
            tk.Label(frame, text=text).grid(row=0, column=column, padx=3)

        self.preview_labels[kind] = {}
        self.last_labels[kind] = {}

        for row, ch in enumerate(self.channels[kind], start=1):
            tk.Label(frame, text=f"Channel {ch}").grid(row=row, column=0)

            tk.Spinbox(
                frame,
                from_=0, to=spec["max"],
                textvariable=self.input_vars[kind][ch],
                width=6
            ).grid(row=row, column=1)

            preview = tk.Label(frame, width=10)
            preview.grid(row=row, column=2)
            self.preview_labels[kind][ch] = preview

            button = tk.Button(frame, text="Apply",
                               command=lambda k=kind, c=ch: self.apply(k, c))
            button.grid(row=row, column=3, padx=3, pady=1)
            self.apply_buttons.append(button)

            last = tk.Label(frame, width=16, fg="grey30")
            last.grid(row=row, column=4)
            self.last_labels[kind][ch] = last

            # Refresh the preview whenever the input changes
            self.input_vars[kind][ch].trace_add(
                "write",
                lambda *args, k=kind, c=ch: self.update_preview(k, c)
            )
            self.update_preview(kind, ch)
            self.update_last(kind, ch)

    # ------------------------------------------------------------------ #
    #  Command submission  (GUI thread)
    # ------------------------------------------------------------------ #

    def submit(self, name, *args):
        """Log a command and hand it to the worker. One command at a time."""
        if self.busy or self.closing:
            return
        self.busy = True
        call = format_call(name, args)
        self.log(f"> {call}\n", "cmd")
        self.set_status(f"Running {call}")
        self.refresh_controls()
        self.worker.submit(name, *args)

    def parse_code(self, kind, ch):
        """Return the typed code as an int, or None if it is not valid."""
        text = self.input_vars[kind][ch].get().strip()
        if not (text.isascii() and text.isdigit()):
            return None
        value = int(text)
        return value if value <= KINDS[kind]["max"] else None

    def apply(self, kind, ch):
        """Send one channel's typed code, after checking it here first."""
        spec = KINDS[kind]
        value = self.parse_code(kind, ch)
        if value is None:
            message = (f"{spec['name']} code for channel {ch} must be a whole "
                       f"number from 0 to {spec['max']}. Nothing was sent.")
            self.log(f"[INPUT] {message}\n", "err")
            messagebox.showwarning("Invalid input", message)
            return
        self.submit(spec["method"], ch, value)

    # ------------------------------------------------------------------ #
    #  Worker events  (polled on the GUI thread)
    # ------------------------------------------------------------------ #

    def poll_events(self):
        """Apply everything the worker has reported, then poll again."""
        if self.destroyed:
            return
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            self.handle_event(event)
            if self.destroyed:
                return
        self.refresh_controls()
        self.root.after(POLL_MS, self.poll_events)

    def handle_event(self, event):
        kind = event[0]
        if kind == "output":
            self.log(event[2], event[1])
        elif kind == "done":
            self.busy = False
            self.command_done(event[1], event[2])
        elif kind == "error":
            self.busy = False
            self.command_failed(event[1], event[2], event[3])
        elif kind == "stopped":
            self.finish_exit()

    def command_done(self, name, args):
        """Record a completed request. Completion is software-level, not measured."""
        call = format_call(name, args)

        if name == "connect":
            # connect() drives every output LOW, so both enables start requested OFF
            self.link = "connected"
            self.rails_on = False
            self.amps_on_state = False
            self.forget_sent()
            self.log("[OK] Controller connected\n", "ok")
            self.set_status("Connected", "green")
            return

        if name == "close":
            self.mark_disconnected()
            self.log("[OK] close() completed\n", "ok")
            if not self.closing:
                self.set_status("Not connected", "grey")
            return

        if name == "power_on":
            self.rails_on = True
            self.forget_sent()  # Devices just powered up; settings unknown
        elif name == "power_off":
            self.rails_on = False
            self.amps_on_state = False
            self.forget_sent()
        elif name == "amps_on":
            self.amps_on_state = True
        elif name == "amps_off":
            self.amps_on_state = False
        elif name in ("send_phase", "send_attn"):
            kind = "phase" if name == "send_phase" else "attn"
            ch, val = args
            self.last_sent[kind][ch] = val
            self.update_last(kind, ch)

        self.log(f"[OK] {call} completed\n", "ok")
        self.set_status("Connected | Command completed", "green")

    def command_failed(self, name, args, error):
        """Report a failed command and decide whether the hardware state is still known."""
        call = format_call(name, args)
        detail = describe_error(error)

        if name == "connect":
            self.link = "disconnected"
            self.log(f"[ERROR] {call}: {detail}\n", "err")
            self.set_status("Connection failed", "red")
            self.alert("error", "Connection Error", detail)
            return

        if name == "close":
            # The worker has dropped the controller; outputs may not be LOW
            self.mark_disconnected()
            self.log(f"[ERROR] {call}: {detail}\n", "err")
            self.set_status("Disconnected, but shutdown reported errors", "red")
            if self.closing:
                self.shutdown_error = detail
            else:
                self.alert("error", "Shutdown Error", detail)
            return

        if is_rejection(error):
            # Refused before any write; previous state still stands
            self.log(f"[REJECTED] {call}: {error}\n", "err")
            self.set_status("Connected | Command rejected", "green")
            self.alert("warning", "Command rejected", str(error))
            return

        # Anything else may have stopped part-way through a hardware change
        self.link = "fault"
        self.rails_on = None
        self.amps_on_state = None
        self.forget_sent()
        self.log(f"[FAULT] {call}: {detail}\n", "err")
        self.log("[FAULT] Hardware state unknown. Disconnect, check the bench, "
                 "then reconnect. Nothing will be resent automatically.\n", "err")
        self.set_status("State unknown after error", "red")
        self.alert("error", "Hardware Error",
                   f"{detail}\n\nHardware state is unknown. Use Disconnect, "
                   "check the bench, then reconnect.")

    # ------------------------------------------------------------------ #
    #  Display helpers
    # ------------------------------------------------------------------ #

    def refresh_controls(self):
        """Enable only the buttons that make sense in the current state."""
        idle = not self.busy and not self.closing
        connected = self.link == "connected"
        rails_up = idle and connected and self.rails_on is True

        self.set_enabled(self.connect_btn, idle and self.link == "disconnected")
        self.set_enabled(self.disconnect_btn, idle and self.link in ("connected", "fault"))
        self.set_enabled(self.von_btn, idle and connected and self.rails_on is False)
        for button in [self.voff_btn, self.pon_btn, self.poff_btn] + self.apply_buttons:
            self.set_enabled(button, rails_up)
        self.set_enabled(self.exit_btn, not self.closing)

        self.power_state.config(
            text=f"IC rails: {self.request_word(self.rails_on)}     "
                 f"Amplifiers: {self.request_word(self.amps_on_state)}"
        )

    @staticmethod
    def set_enabled(widget, enabled):
        widget.config(state="normal" if enabled else "disabled")

    @staticmethod
    def request_word(state):
        if state is None:
            return "unknown"
        return "ON requested" if state else "OFF requested"

    def set_status(self, text, color=None):
        self.status.config(text=text)
        if color is not None:
            self.status_dot.config(fg=color)

    def alert(self, level, title, message):
        """Show a dialog unless the window is closing (the console still has it)."""
        if self.closing:
            return
        if level == "warning":
            messagebox.showwarning(title, message)
        else:
            messagebox.showerror(title, message)

    def mark_disconnected(self):
        self.link = "disconnected"
        self.rails_on = None
        self.amps_on_state = None
        self.forget_sent()

    def forget_sent(self):
        """Mark every last-sent value unknown (reconnect, power change or fault)."""
        for kind, chans in self.last_sent.items():
            for ch in chans:
                chans[ch] = None
                self.update_last(kind, ch)

    def update_preview(self, kind, ch):
        """Show the nominal value for the typed code. Sends nothing."""
        value = self.parse_code(kind, ch)
        text = "—" if value is None else format_value(kind, value)
        self.preview_labels[kind][ch].config(text=text)

    def update_last(self, kind, ch):
        value = self.last_sent[kind][ch]
        text = "unknown" if value is None else f"{value} ({format_value(kind, value)})"
        self.last_labels[kind][ch].config(text=text)

    def log(self, text, tag="out"):
        """Append text to the console, dropping the oldest lines past the limit."""
        self.console.config(state="normal")
        self.console.insert("end", text, tag)
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > CONSOLE_MAX_LINES:
            self.console.delete("1.0", f"{lines - CONSOLE_MAX_LINES + 1}.0")
        self.console.see("end")
        self.console.config(state="disabled")

    def copy_console(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.console.get("1.0", "end-1c"))

    def clear_console(self):
        self.console.config(state="normal")
        self.console.delete("1.0", "end")
        self.console.config(state="disabled")

    # ------------------------------------------------------------------ #
    #  Shutdown
    # ------------------------------------------------------------------ #

    def close(self):
        """
        Stop accepting commands, let any running command finish, then
        request controller shutdown (power off, release pins and SPI) in the
        worker before closing the window. Software request only, not an
        emergency stop.
        """
        if self.closing:
            # Second close while a USB call may be stuck
            if messagebox.askyesno(
                "Shutdown pending",
                "Shutdown has not finished; a USB operation may be stuck.\n\n"
                "Close anyway? The hardware state will be unknown, so remove "
                "power at the bench."
            ):
                self.finish_exit(forced=True)
            return

        self.closing = True
        self.log("> close()  [window closing]\n", "cmd")
        self.set_status("Shutting down...", "grey")
        self.refresh_controls()
        self.worker.submit("close")
        self.worker.stop()
        self.root.after(SHUTDOWN_WARN_MS, self.warn_shutdown_pending)

    def warn_shutdown_pending(self):
        if not self.destroyed:
            self.set_status("Shutdown pending: waiting for the current USB operation. "
                            "Remove power at the bench if this persists.", "red")

    def finish_exit(self, forced=False):
        """Restore the terminal streams and close the window."""
        if self.destroyed:
            return
        self.destroyed = True
        sys.stdout, sys.stderr = self.orig_stdout, self.orig_stderr
        if self.shutdown_error and not forced:
            messagebox.showerror("Shutdown Error", self.shutdown_error)
        self.root.destroy()  # closes the GUI window


if __name__ == "__main__":
    root = tk.Tk()
    app = PhasedArrayGUI(root)
    root.mainloop()
