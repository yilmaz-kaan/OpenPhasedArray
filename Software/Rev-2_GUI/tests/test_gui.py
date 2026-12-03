import io
import sys
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

try:
    import tkinter as tk
except ImportError:  # Tkinter missing from this Python install
    tk = None

from controller import ArrayController

# Run on an isolated FT232H only: USB connected, array wiring removed.
# The scenario enables the rail and amplifier lines and sends phase/attenuation codes.

# Each step: (label, controller call, GUI action)
# GUI actions: ("submit", method, args) clicks a button; ("apply", kind, channel, typed text)
# types into a channel's spinbox and clicks its Apply button.
SCENARIO = [
    ("connect",               ("connect", ()),           ("submit", "connect", ())),
    ("PON before VON",        ("amps_on", ()),           ("submit", "amps_on", ())),
    ("VON",                   ("power_on", ()),          ("submit", "power_on", ())),
    ("phase ch0 = 16",        ("send_phase", (0, 16)),   ("apply", "phase", 0, "16")),
    ("phase ch3 = 63",        ("send_phase", (3, 63)),   ("apply", "phase", 3, "63")),
    ("attn ch1 = 127",        ("send_attn", (1, 127)),   ("apply", "attn", 1, "127")),
    ("attn ch2 = 7 (as 007)", ("send_attn", (2, 7)),     ("apply", "attn", 2, "007")),
    ("PON",                   ("amps_on", ()),           ("submit", "amps_on", ())),
    ("POFF",                  ("amps_off", ()),          ("submit", "amps_off", ())),
    ("VOFF",                  ("power_off", ()),         ("submit", "power_off", ())),
    ("disconnect",            ("close", ()),             ("submit", "close", ())),
]

COMMAND_TIMEOUT_S = 10


def pin_levels(ctrl):
    """Read back every GPIO level, or None once the pins are released."""
    if ctrl is None or not ctrl.gpio:
        return None
    return {name: bool(pin.value) for name, pin in ctrl.gpio.items()}


@unittest.skipIf(tk is None, "Tkinter is not available in this Python environment.")
class GuiMatchesCommandLineTests(unittest.TestCase):
    # Runs the same scenario directly and through gui.py on an isolated FT232H,
    # then checks each step gives the same result, controller prints, and pin levels.

    def setUp(self):
        self.orig_stdout, self.orig_stderr = sys.stdout, sys.stderr
        self.app = None
        self.root = None

    def tearDown(self):
        # Make sure the GUI releases the adapter even if a check failed
        if self.app is not None and not self.app.destroyed:
            self.app.close()
            self.pump(lambda: self.app.destroyed)
        elif self.root is not None:
            self.root.destroy()
        sys.stdout, sys.stderr = self.orig_stdout, self.orig_stderr

    # ------------------------------------------------------------------ #
    #  Command-line path
    # ------------------------------------------------------------------ #

    def run_direct(self):
        """Call ArrayController methods directly, as from a Python prompt or script."""
        ctrl = ArrayController()
        results = []
        try:
            for label, (method, args), _ in SCENARIO:
                output = io.StringIO()
                try:
                    with redirect_stdout(output):
                        getattr(ctrl, method)(*args)
                except Exception as e:
                    outcome = type(e).__name__
                else:
                    outcome = "ok"
                results.append((label, outcome, output.getvalue(), pin_levels(ctrl)))
        finally:
            ctrl.close()
        return results

    # ------------------------------------------------------------------ #
    #  GUI path
    # ------------------------------------------------------------------ #

    def pump(self, done):
        """Run the Tk event loop until done() is true."""
        deadline = time.monotonic() + COMMAND_TIMEOUT_S
        while not done():
            if time.monotonic() > deadline:
                self.fail("GUI command did not finish in time.")
            self.root.update()
            time.sleep(0.01)

    def controller_output(self):
        """Controller prints (stdout) in the console, without the GUI's own lines."""
        ranges = self.app.console.tag_ranges("out")
        return "".join(self.app.console.get(start, end)
                       for start, end in zip(ranges[0::2], ranges[1::2]))

    def run_gui(self):
        """Drive gui.py's own buttons and inputs, with dialogs recorded instead of shown."""
        import gui

        self.root = tk.Tk()
        self.root.withdraw()
        with mock.patch.object(gui, "messagebox") as dialogs:
            self.app = app = gui.PhasedArrayGUI(self.root)

            # Record how the GUI classified each command
            outcomes = []
            done, failed = app.command_done, app.command_failed
            app.command_done = lambda n, a: (outcomes.append("ok"), done(n, a))
            app.command_failed = lambda n, a, e: (outcomes.append(type(e).__name__),
                                                  failed(n, a, e))

            results = []
            for label, _, action in SCENARIO:
                app.clear_console()
                count = len(outcomes)
                if action[0] == "apply":
                    _, kind, ch, text = action
                    app.input_vars[kind][ch].set(text)
                    app.apply(kind, ch)
                else:
                    app.submit(action[1], *action[2])
                self.pump(lambda: len(outcomes) > count and not app.busy)
                results.append((label, outcomes[-1], self.controller_output(),
                                pin_levels(app.worker.ctrl)))

            self.check_gui_only(app, gui, dialogs)
        return results

    def check_gui_only(self, app, gui, dialogs):
        """GUI behavior with no command-line equivalent: input checks and typing."""
        # Reconnect so the checks run with the rails requested on
        app.submit("connect")
        self.pump(lambda: not app.busy)
        app.submit("power_on")
        self.pump(lambda: not app.busy)
        before = pin_levels(app.worker.ctrl)

        # Checks that typing alone sends nothing.
        app.clear_console()
        for text in ("6", "63", "6a", ""):
            app.input_vars["phase"][1].set(text)
            self.root.update()
        self.assertEqual(app.console.get("1.0", "end-1c"), "")
        self.assertEqual(pin_levels(app.worker.ctrl), before)

        # Checks that out-of-range or non-numeric input is refused before any command.
        for kind, text in (("phase", "64"), ("phase", "-1"), ("phase", "1.5"),
                           ("attn", "128"), ("attn", "abc")):
            with self.subTest(kind=kind, text=text):
                dialogs.reset_mock()
                app.clear_console()
                app.input_vars[kind][1].set(text)
                app.apply(kind, 1)
                self.root.update()
                self.assertFalse(app.busy)
                self.assertTrue(dialogs.showwarning.called)
                self.assertNotIn("> ", app.console.get("1.0", "end-1c"))
                self.assertEqual(pin_levels(app.worker.ctrl), before)

        # Checks that last-sent values are unknown after reconnecting (nothing replayed).
        for values in app.last_sent.values():
            self.assertTrue(all(v is None for v in values.values()))

        app.submit("close")
        self.pump(lambda: not app.busy)

    # ------------------------------------------------------------------ #
    #  Comparison
    # ------------------------------------------------------------------ #

    # Checks the GUI gives the same outcome, prints, and pin levels as direct calls.
    def test_gui_matches_command_line(self):
        direct = self.run_direct()
        through_gui = self.run_gui()

        self.assertEqual(len(direct), len(through_gui))
        for (label, d_outcome, d_output, d_pins), (_, g_outcome, g_output, g_pins) \
                in zip(direct, through_gui):
            with self.subTest(step=label):
                self.assertEqual(g_outcome, d_outcome, "result")
                self.assertEqual(g_output, d_output, "controller prints")
                self.assertEqual(g_pins, d_pins, "pin levels")

        # Checks the scenario itself behaved as expected, so a matching failure is not missed.
        outcomes = {label: outcome for label, outcome, _, _ in direct}
        self.assertEqual(outcomes.pop("PON before VON"), "RuntimeError")
        self.assertTrue(all(outcome == "ok" for outcome in outcomes.values()), outcomes)


if __name__ == "__main__":
    unittest.main(verbosity=2)
