import os
import re
import csv
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk


# --- Constants from analysis.py ---
PHASE_STEP = 5.625  # Degrees per step
AMP_STEP = 0.254    # dB per step
PAIRS_TO_CHECK = [(1, 2), (1, 3), (1, 4), (2, 3), (2, 4), (3, 4)]


class PlotCanvasFrame(ttk.Frame):
    """Reusable Matplotlib canvas + navigation toolbar container."""
    def __init__(self, parent, figsize=(7, 5.5)):
        super().__init__(parent)
        self.fig = Figure(figsize=figsize, dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.toolbar = NavigationToolbar2Tk(self.canvas, self)
        self.toolbar.update()

    def clear(self):
        self.fig.clear()

    def redraw(self):
        self.fig.tight_layout()
        self.canvas.draw()


class BeamformPlotViewer(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("BEAMFORM RF Analysis & Pattern Viewer")
        self.geometry("1180x740")

        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        self._build_rad_pattern_tab()
        self._build_azimuth_sweep_tab()
        self._build_vna_analysis_tab()

    # Reusable Folder Picker UI Helper
    @staticmethod
    def _create_folder_selector(parent, label_text, path_var, browse_cmd, refresh_cmd):
        ttk.Label(parent, text=label_text, font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(4, 2))
        entry = ttk.Entry(parent, textvariable=path_var)
        entry.pack(fill=tk.X, pady=(0, 4))
        entry.bind("<Return>", lambda e: refresh_cmd())

        btn_row = ttk.Frame(parent)
        btn_row.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(btn_row, text="Browse Folder...", command=browse_cmd).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        ttk.Button(btn_row, text="Refresh", command=refresh_cmd, width=9).pack(side=tk.RIGHT)

    # TAB 1: Dataset Radiation Patterns (build_rad_patterns)
    def _build_rad_pattern_tab(self):
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="1. Dataset Patterns")

        controls = ttk.Frame(tab, width=300, padding=10)
        controls.pack(side=tk.LEFT, fill=tk.Y)
        controls.pack_propagate(False)

        self.rad_canvas = PlotCanvasFrame(tab)
        self.rad_canvas.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        ttk.Label(controls, text="Dataset Pattern Viewer", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))

        default_dir = os.path.join(os.getcwd(), "extracted_patterns_polar")
        self.rad_folder_var = tk.StringVar(value=default_dir)
        self.rad_file_map = {}  # display label -> full file path

        self._create_folder_selector(
            controls, "Patterns Folder:", self.rad_folder_var,
            self._browse_rad_folder, self._refresh_rad_files
        )

        ttk.Label(controls, text="Select Angle / File:", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(4, 2))
        self.rad_combo_var = tk.StringVar()
        self.rad_combo = ttk.Combobox(controls, textvariable=self.rad_combo_var, state="readonly")
        self.rad_combo.pack(fill=tk.X, pady=(0, 8))
        self.rad_combo.bind("<<ComboboxSelected>>", lambda e: self._on_rad_selected())

        self.rad_status = ttk.Label(controls, text="", wraplength=270)
        self.rad_status.pack(anchor="w", pady=6)

        self._refresh_rad_files()

    def _browse_rad_folder(self):
        folder = filedialog.askdirectory(title="Select Extracted Patterns Folder", initialdir=os.getcwd())
        if folder:
            self.rad_folder_var.set(folder)
            self._refresh_rad_files()

    def _refresh_rad_files(self):
        folder = self.rad_folder_var.get().strip()
        self.rad_file_map.clear()

        if not os.path.isdir(folder):
            self.rad_combo["values"] = []
            self.rad_combo_var.set("")
            self.rad_status.config(text=f"Folder not found:\n{folder}\nClick 'Browse Folder...' to select one.")
            self._plot_polar_pattern(self.rad_canvas, np.array([]), np.array([]), "Select a Dataset Patterns Folder")
            return

        csv_files = [f for f in os.listdir(folder) if f.lower().endswith(".csv")]
        if not csv_files:
            self.rad_combo["values"] = []
            self.rad_combo_var.set("")
            self.rad_status.config(text="No CSV files found in this folder.")
            self._plot_polar_pattern(self.rad_canvas, np.array([]), np.array([]), "No Pattern CSVs Found")
            return

        # Sort numerically by steering angle if filename contains something like "-015deg" or "15deg"
        def _sort_key(fname):
            m = re.search(r"([+-]?\d+(?:\.\d+)?)\s*deg", fname, re.IGNORECASE)
            return (0, float(m.group(1)), fname) if m else (1, 0.0, fname.lower())

        csv_files.sort(key=_sort_key)

        labels = []
        for fname in csv_files:
            m = re.search(r"([+-]?\d+(?:\.\d+)?)\s*deg", fname, re.IGNORECASE)
            if m:
                ang_val = float(m.group(1))
                ang_str = f"{ang_val:+g}°" if ang_val != 0 else "0°"
                label = f"{ang_str}  ({fname})"
            else:
                label = fname
            labels.append(label)
            self.rad_file_map[label] = os.path.join(folder, fname)

        self.rad_combo["values"] = labels
        self.rad_combo.current(0)
        self._on_rad_selected()

    def _on_rad_selected(self):
        label = self.rad_combo_var.get()
        path = self.rad_file_map.get(label)
        if not path:
            return
        try:
            angles, powers = self._read_angle_power_csv(path)
            if len(angles) == 0:
                raise ValueError("No valid numeric angle/power rows found.")
            peak_idx = int(np.argmax(powers))
            self.rad_status.config(
                text=f"File: {os.path.basename(path)}\n"
                     f"Points: {len(angles)}\n"
                     f"Peak: {powers[peak_idx]:+.2f} dBm @ {angles[peak_idx]:+.1f}°"
            )
            self._plot_polar_pattern(self.rad_canvas, angles, powers, f"Dataset Pattern: {label}")
        except Exception as e:
            self.rad_status.config(text=f"Error reading file:\n{e}")
            self._plot_polar_pattern(self.rad_canvas, np.array([]), np.array([]), "Error Loading CSV")

    # TAB 2: Live / Saved Azimuth Sweep (azimuth_pattern_sweep.py)
    def _build_azimuth_sweep_tab(self):
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="2. Azimuth Sweep")

        controls = ttk.Frame(tab, width=300, padding=10)
        controls.pack(side=tk.LEFT, fill=tk.Y)
        controls.pack_propagate(False)

        self.sweep_canvas = PlotCanvasFrame(tab)
        self.sweep_canvas.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        ttk.Label(controls, text="Azimuth Pattern Sweep", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))

        # Folder + Dropdown for saved sweeps
        default_sweep_dir = os.path.join(os.getcwd(), "pattern_measurements")
        self.sweep_folder_var = tk.StringVar(value=default_sweep_dir)
        self.sweep_file_map = {}

        self._create_folder_selector(
            controls, "Sweep Logs Folder:", self.sweep_folder_var,
            self._browse_sweep_folder, self._refresh_sweep_files
        )

        ttk.Label(controls, text="Select Saved Sweep CSV:", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(2, 2))
        self.sweep_combo_var = tk.StringVar()
        self.sweep_combo = ttk.Combobox(controls, textvariable=self.sweep_combo_var, state="readonly")
        self.sweep_combo.pack(fill=tk.X, pady=(0, 10))
        self.sweep_combo.bind("<<ComboboxSelected>>", lambda e: self._on_sweep_selected())

        ttk.Separator(controls, orient="horizontal").pack(fill=tk.X, pady=6)

        # Live / Dry-Run Sweep Controls
        ttk.Label(controls, text="Run New Sweep", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(4, 4))

        self.start_angle_var = tk.DoubleVar(value=-90.0)
        self.stop_angle_var = tk.DoubleVar(value=90.0)
        self.step_angle_var = tk.DoubleVar(value=2.0)
        self.steer_sim_var = tk.DoubleVar(value=0.0)
        self.dry_run_var = tk.BooleanVar(value=True)

        for label, var in [
            ("Start Angle (deg):", self.start_angle_var),
            ("Stop Angle (deg):", self.stop_angle_var),
            ("Step Size (deg):", self.step_angle_var),
            ("Dry-Run Peak (deg):", self.steer_sim_var),
        ]:
            row = ttk.Frame(controls)
            row.pack(fill=tk.X, pady=2)
            ttk.Label(row, text=label).pack(side=tk.LEFT)
            ttk.Entry(row, textvariable=var, width=8).pack(side=tk.RIGHT)

        ttk.Checkbutton(controls, text="Dry-Run Mode (Simulated)", variable=self.dry_run_var).pack(anchor="w", pady=6)
        ttk.Button(controls, text="Run Azimuth Sweep", command=self._run_azimuth_sweep).pack(fill=tk.X, pady=4)

        self.sweep_status = ttk.Label(controls, text="", wraplength=270)
        self.sweep_status.pack(anchor="w", pady=8)

        self._refresh_sweep_files()

    def _browse_sweep_folder(self):
        folder = filedialog.askdirectory(title="Select Sweep Measurements Folder", initialdir=os.getcwd())
        if folder:
            self.sweep_folder_var.set(folder)
            self._refresh_sweep_files()

    def _refresh_sweep_files(self):
        folder = self.sweep_folder_var.get().strip()
        self.sweep_file_map.clear()

        if not os.path.isdir(folder):
            self.sweep_combo["values"] = []
            self.sweep_combo_var.set("")
            self.sweep_status.config(text=f"Folder not found:\n{folder}\nBrowse for a folder or run a Dry-Run sweep.")
            self._plot_polar_pattern(self.sweep_canvas, np.array([]), np.array([]), "Select a Sweep Folder or Run Sweep")
            return

        csv_files = sorted(
            [f for f in os.listdir(folder) if f.lower().endswith(".csv")],
            reverse=True  # newest timestamped files first
        )
        if not csv_files:
            self.sweep_combo["values"] = []
            self.sweep_combo_var.set("")
            self.sweep_status.config(text="No sweep CSV files found in this folder.")
            self._plot_polar_pattern(self.sweep_canvas, np.array([]), np.array([]), "No Sweep CSVs Found")
            return

        for fname in csv_files:
            self.sweep_file_map[fname] = os.path.join(folder, fname)

        self.sweep_combo["values"] = csv_files
        self.sweep_combo.current(0)
        self._on_sweep_selected()

    def _on_sweep_selected(self):
        fname = self.sweep_combo_var.get()
        path = self.sweep_file_map.get(fname)
        if not path:
            return
        try:
            angles, powers = self._read_angle_power_csv(path)
            if len(angles) == 0:
                raise ValueError("No valid numeric angle/power rows found.")
            peak_idx = int(np.argmax(powers))
            self.sweep_status.config(
                text=f"Loaded: {fname}\n"
                     f"Points: {len(angles)}\n"
                     f"Peak: {powers[peak_idx]:+.2f} dBm @ {angles[peak_idx]:+.1f}°"
            )
            self._plot_polar_pattern(self.sweep_canvas, angles, powers, f"Azimuth Sweep: {fname}")
        except Exception as e:
            self.sweep_status.config(text=f"Error reading sweep CSV:\n{e}")

    def _run_azimuth_sweep(self):
        start = self.start_angle_var.get()
        stop = self.stop_angle_var.get()
        step = self.step_angle_var.get()

        if step <= 0 or stop <= start:
            messagebox.showwarning("Invalid Parameters", "Ensure Stop > Start and Step > 0.")
            return

        if not self.dry_run_var.get():
            messagebox.showinfo(
                "Hardware Mode",
                "Connect your Turntable & SpectrumAnalyzer classes from azimuth_pattern_sweep.py here.\n"
                "Falling back to Dry-Run simulation for preview."
            )

        angles = np.arange(start, stop + step / 2.0, step)
        peak_deg = self.steer_sim_var.get()
        psi = np.pi * (np.sin(np.radians(angles)) - np.sin(np.radians(peak_deg)))
        with np.errstate(divide="ignore", invalid="ignore"):
            af = np.where(np.abs(psi) < 1e-9, 1.0, np.abs(np.sin(2 * psi) / (4 * np.sin(psi / 2))))
        powers_dbm = -20.0 + 20.0 * np.log10(np.maximum(af, 1e-4)) + np.random.normal(0, 0.3, size=len(angles))

        peak_idx = int(np.argmax(powers_dbm))
        self.sweep_status.config(
            text=f"Simulated sweep ({len(angles)} pts)\n"
                 f"Peak: {powers_dbm[peak_idx]:+.2f} dBm @ {angles[peak_idx]:+.1f}°"
        )
        self._plot_polar_pattern(self.sweep_canvas, angles, powers_dbm, f"Simulated Sweep ({start:+.0f}° to {stop:+.0f}°)")

    # TAB 3: VNA S21 & Calibration Analysis (analysis.py)
    def _build_vna_analysis_tab(self):
        tab = ttk.Frame(self.notebook)
        self.notebook.add(tab, text="3. VNA S21 & Calibration")

        controls = ttk.Frame(tab, width=310, padding=10)
        controls.pack(side=tk.LEFT, fill=tk.Y)
        controls.pack_propagate(False)

        self.vna_canvas = PlotCanvasFrame(tab)
        self.vna_canvas.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.vna_data = {}       # "port1".."port4" -> {'freqs', 'complex'}
        self.vna_csv_files = {}  # filename -> full path

        ttk.Label(controls, text="VNA S21 Calibration", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))

        vna_sub = os.path.join(os.getcwd(), "vna_data")
        default_vna_dir = vna_sub if os.path.isdir(vna_sub) else os.getcwd()
        self.vna_folder_var = tk.StringVar(value=default_vna_dir)

        self._create_folder_selector(
            controls, "VNA CSV Folder:", self.vna_folder_var,
            self._browse_vna_folder, self._refresh_vna_files
        )

        # Dropdown to choose all 4 ports together or an individual CSV file
        ttk.Label(controls, text="Select Port / File:", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(2, 2))
        self.vna_file_var = tk.StringVar()
        self.vna_combo = ttk.Combobox(controls, textvariable=self.vna_file_var, state="readonly")
        self.vna_combo.pack(fill=tk.X, pady=(0, 8))
        self.vna_combo.bind("<<ComboboxSelected>>", lambda e: self._update_vna_plot())

        # Plot view selector
        ttk.Label(controls, text="Plot View:", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(4, 2))
        self.vna_view_var = tk.StringVar(value="raw")
        for text, val in [
            ("Raw S21 (Mag & Unwrapped Phase)", "raw"),
            ("Phase Imbalance (Calibrated)", "phase"),
            ("Amplitude Imbalance (Calibrated)", "amp"),
        ]:
            ttk.Radiobutton(
                controls, text=text, variable=self.vna_view_var, value=val,
                command=self._update_vna_plot
            ).pack(anchor="w")

        # Interactive Phase Offset Spinboxes
        ttk.Label(controls, text=f"Phase Offsets ({PHASE_STEP}°/step):", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(10, 2))
        self.phase_vars = [tk.IntVar(value=v) for v in [2, 0, 0, 2]]
        phase_grid = ttk.Frame(controls)
        phase_grid.pack(fill=tk.X)
        for i, var in enumerate(self.phase_vars):
            ttk.Label(phase_grid, text=f"P{i+1}").grid(row=0, column=i, padx=4)
            sb = ttk.Spinbox(phase_grid, from_=-32, to=32, textvariable=var, width=5, command=self._update_vna_plot)
            sb.grid(row=1, column=i, padx=4)
            sb.bind("<Return>", lambda e: self._update_vna_plot())

        # Interactive Amplitude Offset Spinboxes
        ttk.Label(controls, text=f"Amp Offsets ({AMP_STEP} dB/step):", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(10, 2))
        self.amp_vars = [tk.IntVar(value=v) for v in [0, 0, 0, 0]]
        amp_grid = ttk.Frame(controls)
        amp_grid.pack(fill=tk.X)
        for i, var in enumerate(self.amp_vars):
            ttk.Label(amp_grid, text=f"P{i+1}").grid(row=0, column=i, padx=4)
            sb = ttk.Spinbox(amp_grid, from_=-32, to=32, textvariable=var, width=5, command=self._update_vna_plot)
            sb.grid(row=1, column=i, padx=4)
            sb.bind("<Return>", lambda e: self._update_vna_plot())

        # Stats summary box
        ttk.Label(controls, text="Summary:", font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(10, 2))
        self.vna_stats_text = tk.Text(controls, height=8, width=35, font=("Consolas", 8), state=tk.DISABLED)
        self.vna_stats_text.pack(fill=tk.BOTH, expand=True, pady=4)

        self._refresh_vna_files()

    def _browse_vna_folder(self):
        folder = filedialog.askdirectory(title="Select Folder Containing VNA CSVs", initialdir=os.getcwd())
        if folder:
            self.vna_folder_var.set(folder)
            self._refresh_vna_files()

    def _refresh_vna_files(self):
        folder = self.vna_folder_var.get().strip()
        self.vna_data.clear()
        self.vna_csv_files.clear()

        if not os.path.isdir(folder):
            self.vna_combo["values"] = []
            self.vna_file_var.set("")
            self._update_vna_plot()
            return

        # Load standard 1.csv - 4.csv for 4-port calibration comparison
        for i in range(1, 5):
            filepath = os.path.join(folder, f"{i}.csv")
            if os.path.exists(filepath):
                parsed = self._read_vna_csv(filepath)
                if parsed is not None:
                    self.vna_data[f"port{i}"] = parsed

        # Also list all CSVs in the folder for single-file inspection
        csv_files = sorted([f for f in os.listdir(folder) if f.lower().endswith(".csv")])
        for fname in csv_files:
            self.vna_csv_files[fname] = os.path.join(folder, fname)

        options = []
        if self.vna_data:
            options.append("All Ports (1.csv - 4.csv)")
        options.extend(csv_files)

        self.vna_combo["values"] = options
        if options:
            self.vna_combo.current(0)
        else:
            self.vna_file_var.set("")

        self._update_vna_plot()

    @staticmethod
    def _read_vna_csv(filepath):
        try:
            raw = np.loadtxt(filepath, delimiter=",", skiprows=3, usecols=range(9))
            return {
                "freqs": raw[:, 0],
                "complex": raw[:, 5] + 1j * raw[:, 6],
            }
        except Exception:
            return None

    def _update_vna_plot(self):
        self.vna_canvas.clear()
        view = self.vna_view_var.get()
        selected = self.vna_file_var.get()
        stats_lines = []

        if not selected:
            ax = self.vna_canvas.fig.add_subplot(111)
            ax.text(0.5, 0.5, "No VNA CSV files loaded.\nSelect a folder containing 1.csv - 4.csv.",
                    ha="center", va="center", fontsize=11)
            ax.axis("off")
            self._set_vna_stats("No data loaded.")
            self.vna_canvas.redraw()
            return

        # If a single CSV file is selected in the dropdown, plot its Raw S21
        if selected != "All Ports (1.csv - 4.csv)":
            parsed = self._read_vna_csv(self.vna_csv_files[selected])
            if parsed is None:
                ax = self.vna_canvas.fig.add_subplot(111)
                ax.text(0.5, 0.5, f"Could not parse '{selected}' as a 9-column VNA S21 CSV.",
                        ha="center", va="center", fontsize=10)
                ax.axis("off")
                self._set_vna_stats(f"Parse error: {selected}")
                self.vna_canvas.redraw()
                return

            f_ghz = parsed["freqs"] / 1e9
            s = parsed["complex"]
            mag_db = 20 * np.log10(np.abs(s))
            phase_deg = np.degrees(np.unwrap(np.angle(s)))

            ax_mag = self.vna_canvas.fig.add_subplot(211)
            ax_phase = self.vna_canvas.fig.add_subplot(212, sharex=ax_mag)
            ax_mag.plot(f_ghz, mag_db, lw=1.5, label=selected)
            ax_phase.plot(f_ghz, phase_deg, lw=1.5, label=selected)

            ax_mag.set_ylabel("Magnitude (dB)")
            ax_mag.set_title(f"Raw S21 Magnitude — {selected}")
            ax_mag.grid(True, alpha=0.3)
            ax_mag.legend(loc="best")

            ax_phase.set_xlabel("Frequency (GHz)")
            ax_phase.set_ylabel("Phase (Degrees)")
            ax_phase.set_title(f"Raw S21 Phase (Unwrapped) — {selected}")
            ax_phase.grid(True, alpha=0.3)
            ax_phase.legend(loc="best")

            self._set_vna_stats(
                f"File: {selected}\n"
                f"Points: {len(f_ghz)}\n"
                f"Avg Gain: {np.mean(mag_db):.2f} dB\n"
                f"Min/Max: {np.min(mag_db):.2f} / {np.max(mag_db):.2f} dB\n\n"
                f"(Select 'All Ports' for\npairwise imbalance views)"
            )
            self.vna_canvas.redraw()
            return

        # All Ports (1.csv - 4.csv) mode
        phase_offsets = [v.get() for v in self.phase_vars]
        amp_offsets = [v.get() for v in self.amp_vars]

        if view == "raw":
            ax_mag = self.vna_canvas.fig.add_subplot(211)
            ax_phase = self.vna_canvas.fig.add_subplot(212, sharex=ax_mag)
            for i in range(1, 5):
                k = f"port{i}"
                if k in self.vna_data:
                    f_ghz = self.vna_data[k]["freqs"] / 1e9
                    s = self.vna_data[k]["complex"]
                    mag_db = 20 * np.log10(np.abs(s))
                    phase_deg = np.degrees(np.unwrap(np.angle(s)))
                    ax_mag.plot(f_ghz, mag_db, lw=1.5, label=f"Port {i}")
                    ax_phase.plot(f_ghz, phase_deg, lw=1.5, label=f"Port {i}")
                    stats_lines.append(f"Port {i}: Avg Gain = {np.mean(mag_db):.2f} dB")

            ax_mag.set_ylabel("Magnitude (dB)")
            ax_mag.set_title("Raw S21 Magnitude (All Ports)")
            ax_mag.grid(True, alpha=0.3)
            ax_mag.legend(loc="best")

            ax_phase.set_xlabel("Frequency (GHz)")
            ax_phase.set_ylabel("Phase (Degrees)")
            ax_phase.set_title("Raw S21 Phase (Unwrapped)")
            ax_phase.grid(True, alpha=0.3)
            ax_phase.legend(loc="best")

        elif view == "phase":
            ax = self.vna_canvas.fig.add_subplot(111)
            for pA, pB in PAIRS_TO_CHECK:
                kA, kB = f"port{pA}", f"port{pB}"
                if kA in self.vna_data and kB in self.vna_data:
                    ratio = self.vna_data[kA]["complex"] / self.vna_data[kB]["complex"]
                    phase_diff = np.degrees(np.unwrap(np.angle(ratio)))
                    corr = phase_diff + (phase_offsets[pA - 1] - phase_offsets[pB - 1]) * PHASE_STEP
                    avg_corr = np.mean(np.abs(corr))
                    f_ghz = self.vna_data[kA]["freqs"] / 1e9
                    ax.plot(f_ghz, corr, lw=1.5, label=f"P{pA}-P{pB} (Avg {avg_corr:.1f}°)")
                    stats_lines.append(f"P{pA}-P{pB}: Avg = {avg_corr:5.2f}°")

            ax.set_xlabel("Frequency (GHz)")
            ax.set_ylabel("Phase Difference (Degrees)")
            ax.set_title(f"Phase Imbalance | Offsets: {phase_offsets} x {PHASE_STEP}°")
            ax.grid(True, alpha=0.3)
            ax.legend(loc="best")

        elif view == "amp":
            ax = self.vna_canvas.fig.add_subplot(111)
            for pA, pB in PAIRS_TO_CHECK:
                kA, kB = f"port{pA}", f"port{pB}"
                if kA in self.vna_data and kB in self.vna_data:
                    ratio = self.vna_data[kA]["complex"] / self.vna_data[kB]["complex"]
                    raw_imb = 20 * np.log10(np.abs(ratio))
                    corr = raw_imb + (amp_offsets[pA - 1] - amp_offsets[pB - 1]) * AMP_STEP
                    avg_corr = np.mean(np.abs(corr))
                    f_ghz = self.vna_data[kA]["freqs"] / 1e9
                    ax.plot(f_ghz, corr, lw=1.5, label=f"P{pA}-P{pB} (Avg {avg_corr:.2f} dB)")
                    stats_lines.append(f"P{pA}-P{pB}: Avg = {avg_corr:5.2f} dB")

            ax.set_xlabel("Frequency (GHz)")
            ax.set_ylabel("Amplitude Difference (dB)")
            ax.set_title(f"Amplitude Imbalance | Offsets: {amp_offsets} x {AMP_STEP} dB")
            ax.grid(True, alpha=0.3)
            ax.legend(loc="best")

        self._set_vna_stats("\n".join(stats_lines))
        self.vna_canvas.redraw()

    def _set_vna_stats(self, text):
        self.vna_stats_text.config(state=tk.NORMAL)
        self.vna_stats_text.delete("1.0", tk.END)
        self.vna_stats_text.insert(tk.END, text)
        self.vna_stats_text.config(state=tk.DISABLED)

    # Shared Helpers
    @staticmethod
    def _read_angle_power_csv(path):
        """
        Reads angle and power columns from either:
          - 2-column CSVs: [angle_deg, power_dbm]
          - azimuth_pattern_sweep.py CSVs: [timestamp, angle_deg, power_dbm, freq_hz]
        """
        angles, powers = [], []
        angle_idx, power_idx = None, None

        with open(path, "r", newline="") as f:
            reader = csv.reader(f)
            for row in reader:
                if len(row) < 2:
                    continue

                # Detect column indices from header row if present
                if angle_idx is None:
                    lower = [c.strip().lower() for c in row]
                    for idx, col in enumerate(lower):
                        if "angle" in col or "theta" in col or "deg" in col:
                            angle_idx = idx
                        elif "power" in col or "dbm" in col or "mag" in col or "gain" in col:
                            power_idx = idx
                    if angle_idx is not None and power_idx is not None:
                        continue  # header row consumed
                    # Fallback if no header names matched
                    try:
                        float(row[0])
                        angle_idx, power_idx = 0, 1
                    except ValueError:
                        # Likely a timestamp in col 0 without recognized header
                        if len(row) >= 3:
                            try:
                                float(row[1])
                                float(row[2])
                                angle_idx, power_idx = 1, 2
                            except ValueError:
                                continue
                        else:
                            continue

                if max(angle_idx, power_idx) >= len(row):
                    continue
                try:
                    angles.append(float(row[angle_idx]))
                    powers.append(float(row[power_idx]))
                except ValueError:
                    continue

        return np.array(angles), np.array(powers)

    @staticmethod
    def _plot_polar_pattern(canvas_frame, angles_deg, powers_dbm, title, dynamic_range=40.0):
        canvas_frame.clear()
        ax = canvas_frame.fig.add_subplot(111, projection="polar")
        ax.set_theta_zero_location("N")
        ax.set_theta_direction(-1)
        ax.set_title(title, pad=18)

        if len(angles_deg) == 0:
            canvas_frame.redraw()
            return

        # Map dBm onto non-negative radius with true dBm ring labels
        peak_dbm = float(np.nanmax(powers_dbm))
        floor_dbm = peak_dbm - dynamic_range
        r_vals = np.clip(powers_dbm - floor_dbm, 0.0, dynamic_range)
        theta_rad = np.radians(angles_deg)

        ax.plot(theta_rad, r_vals, lw=1.8, color="royalblue", label="Measured")
        ax.fill(theta_rad, r_vals, alpha=0.15, color="royalblue")

        # Pad unmeasured rear sector with dashed grey line at noise floor
        if np.max(angles_deg) - np.min(angles_deg) < 355:
            rear_deg = np.linspace(np.max(angles_deg), np.min(angles_deg) + 360.0, 100)
            ax.plot(np.radians(rear_deg), np.zeros_like(rear_deg), "--", color="gray", lw=1.2, label="Unmeasured")

        floor_rounded = math.floor(floor_dbm / 10.0) * 10.0
        ring_dbm = np.arange(floor_rounded, peak_dbm + 1.0, 10.0)
        ring_r = np.clip(ring_dbm - floor_dbm, 0.0, dynamic_range)
        ax.set_ylim(0, dynamic_range * 1.05)
        ax.set_yticks(ring_r)
        ax.set_yticklabels([f"{v:.0f} dBm" for v in ring_dbm], fontsize=8)
        ax.set_thetagrids(range(0, 360, 30))
        ax.legend(loc="lower right", bbox_to_anchor=(1.2, -0.05))
        canvas_frame.redraw()


if __name__ == "__main__":
    app = BeamformPlotViewer()
    app.mainloop()