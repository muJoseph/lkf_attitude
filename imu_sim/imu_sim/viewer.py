"""Tkinter + matplotlib viewer: animate the IMU axes against gravity in an NWU world.

World frame (always drawn): X = North, Y = West, Z = Up, so gravity points down -Z.
The box is the sensor; its coloured axes are the *sensor* x (red), y (green) and
z (blue) axes, posed with the truth attitude from the CSV.
"""
from __future__ import annotations

import io
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Optional

import matplotlib

matplotlib.use("TkAgg")
import numpy as np  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from . import frames  # noqa: E402
from .generator import ImuDataset, load_csv  # noqa: E402

SCENARIO_DIR = Path(__file__).resolve().parent.parent / "scenarios"
AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")  # sensor x, y, z
SPEEDS = ["0.1x", "0.25x", "0.5x", "1x", "2x", "5x"]
TRAIL_SECONDS = 4.0

# Cuboid half-extents in sensor axes: longer along x so "forward" is visible.
BOX_HALF = np.array([0.5, 0.35, 0.06])
_CORNERS = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * BOX_HALF
# Vertex indices of each face; the +x face (nose) is index 0 so it can be tinted.
_FACES = [(4, 5, 7, 6), (0, 1, 3, 2), (2, 3, 7, 6), (0, 1, 5, 4), (1, 3, 7, 5), (0, 2, 6, 4)]
_FACE_COLORS = ["#e377c2", "#c7c7c7", "#c7c7c7", "#c7c7c7", "#c7c7c7", "#c7c7c7"]


class _Tooltip:
    """Minimal hover tooltip (the GUI's settings each get one, per project convention)."""

    def __init__(self, widget: tk.Widget, text: str) -> None:
        self.widget, self.text, self.tip = widget, text, None
        widget.bind("<Enter>", self._show, add="+")
        widget.bind("<Leave>", self._hide, add="+")

    def _show(self, _event=None) -> None:
        if self.tip is not None:
            return
        x = self.widget.winfo_rootx() + 12
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        tk.Label(self.tip, text=self.text, justify="left", background="#ffffe0", relief="solid",
                 borderwidth=1, wraplength=320, padx=6, pady=4).pack()

    def _hide(self, _event=None) -> None:
        if self.tip is not None:
            self.tip.destroy()
            self.tip = None


def _help_icon(parent: tk.Widget, text: str) -> ttk.Label:
    """A small '?' badge that shows `text` on hover."""
    lbl = ttk.Label(parent, text="?", foreground="#1f4e9c", cursor="question_arrow",
                    font=("Segoe UI", 9, "bold"))
    _Tooltip(lbl, text)
    return lbl


class ViewerApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("IMU hover viewer (NWU world)")
        root.geometry("1400x820")

        self.ds: Optional[ImuDataset] = None
        self.frame = "flu"
        self.idx = 0
        self.playing = False
        self._last_tick = 0.0
        self._t_now = 0.0
        self._updating_slider = False
        self._gen_queue: "queue.Queue" = queue.Queue()
        self._bg = None  # cached background of the time-series canvas for blitting

        self._build_ui()
        self._build_scene()
        self._build_plots()
        root.after(40, self._tick)

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        main = ttk.Frame(self.root)
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=3)
        main.columnconfigure(1, weight=2)
        main.rowconfigure(0, weight=1)

        self.fig3d = Figure(figsize=(7, 6), dpi=100)
        self.canvas3d = FigureCanvasTkAgg(self.fig3d, master=main)
        self.canvas3d.get_tk_widget().grid(row=0, column=0, sticky="nsew")

        self.figts = Figure(figsize=(5, 6), dpi=100)
        self.canvasts = FigureCanvasTkAgg(self.figts, master=main)
        self.canvasts.get_tk_widget().grid(row=0, column=1, sticky="nsew")

        bar = ttk.Frame(self.root, padding=6)
        bar.pack(fill="x")

        row1 = ttk.Frame(bar)
        row1.pack(fill="x")
        b = ttk.Button(row1, text="Open CSV…", command=self._open_csv)
        b.pack(side="left")
        _Tooltip(b, "Load an imu.csv written by `python -m imu_sim generate`.")
        self.gen_btn = ttk.Button(row1, text="Generate scenario…", command=self._generate_dialog)
        self.gen_btn.pack(side="left", padx=4)
        _Tooltip(self.gen_btn, "Pick a scenario JSON, run the generator and load the result. "
                               "Output goes to output/<scenario name>/.")
        self.play_btn = ttk.Button(row1, text="Play", width=7, command=self._toggle_play)
        self.play_btn.pack(side="left", padx=(16, 4))
        rb = ttk.Button(row1, text="Restart", width=8, command=lambda: self._seek(0.0))
        rb.pack(side="left")

        ttk.Label(row1, text="Speed").pack(side="left", padx=(16, 2))
        self.speed_var = tk.StringVar(value="1x")
        cb = ttk.Combobox(row1, textvariable=self.speed_var, values=SPEEDS, width=6, state="readonly")
        cb.pack(side="left")
        _help_icon(row1, "Playback speed relative to real time. Hover disturbances are short, "
                         "so 0.25x-0.5x makes them easier to follow.").pack(side="left", padx=2)

        ttk.Label(row1, text="Tilt exaggeration").pack(side="left", padx=(16, 2))
        self.exag_var = tk.DoubleVar(value=3.0)
        sp = ttk.Spinbox(row1, from_=1, to=20, increment=1, textvariable=self.exag_var, width=5,
                         command=self._redraw_scene)
        sp.pack(side="left")
        sp.bind("<Return>", lambda _e: self._redraw_scene())
        _help_icon(row1, "Multiplies roll and pitch for DRAWING ONLY (yaw is untouched). Hover tilts "
                         "are a few degrees, which is hard to see at 1x. The CSV and the numbers "
                         "shown are never scaled. The accel vector is drawn in the exaggerated pose.").pack(
            side="left", padx=2)

        row2 = ttk.Frame(bar)
        row2.pack(fill="x", pady=(6, 0))
        self.trail_var = tk.BooleanVar(value=True)
        self.accel_var = tk.BooleanVar(value=True)
        self.grav_var = tk.BooleanVar(value=True)
        for var, text, tip in (
            (self.trail_var, "Z-axis trail",
             f"Draws the path traced by the tip of the sensor Z axis over the last {TRAIL_SECONDS:g} s, "
             "showing how the sensor wobbles around vertical."),
            (self.accel_var, "Accel vector",
             "Orange arrow = measured specific force (accelerometer output, in g) drawn in the sensor "
             "frame. In a perfect hover it points straight up with length 1 g; gusts and noise bend or "
             "stretch it."),
            (self.grav_var, "Gravity",
             "Magenta arrow = gravity, always pointing down (-Z of the NWU world)."),
        ):
            c = ttk.Checkbutton(row2, text=text, variable=var, command=self._redraw_scene)
            c.pack(side="left")
            _help_icon(row2, tip).pack(side="left", padx=(2, 12))

        self.slider = ttk.Scale(row2, from_=0, to=1, orient="horizontal", command=self._on_slider)
        self.slider.pack(side="left", fill="x", expand=True, padx=8)
        self.time_lbl = ttk.Label(row2, text="t = 0.00 s", width=18)
        self.time_lbl.pack(side="left")

        self.info = ttk.Label(bar, text="No data loaded. Use 'Open CSV…' or 'Generate scenario…'.",
                              font=("Consolas", 10))
        self.info.pack(fill="x", pady=(6, 0))
        self.status = ttk.Label(bar, text="", foreground="#555555")
        self.status.pack(fill="x")

    def _build_scene(self) -> None:
        ax = self.fig3d.add_subplot(111, projection="3d")
        self.ax3d = ax
        lim = 1.3
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_zlim(-lim, lim)
        ax.set_box_aspect((1, 1, 1))
        ax.set_xlabel("North (X)")
        ax.set_ylabel("West (Y)")
        ax.set_zlabel("Up (Z)")
        ax.view_init(elev=22, azim=-58)
        ax.set_title("NWU world, sensor axes (x red, y green, z blue)")

        # Static world axes (thin grey) so rotation is judged against something fixed.
        for vec, label in (((1.2, 0, 0), "N"), ((0, 1.2, 0), "W"), ((0, 0, 1.2), "U")):
            ax.plot([0, vec[0]], [0, vec[1]], [0, vec[2]], color="0.6", lw=1, ls="--")
            ax.text(*vec, label, color="0.35", fontsize=11, fontweight="bold")
        g = np.linspace(-1.2, 1.2, 7)
        for v in g:  # ground grid at z = -1.2
            ax.plot([-1.2, 1.2], [v, v], [-1.2, -1.2], color="0.85", lw=0.6)
            ax.plot([v, v], [-1.2, 1.2], [-1.2, -1.2], color="0.85", lw=0.6)

        (self.grav_line,) = ax.plot([0, 0], [0, 0], [0, -1.0], color="#c2189b", lw=4, alpha=0.8)
        self.grav_txt = ax.text(0, 0, -1.1, "g", color="#c2189b", fontsize=12, fontweight="bold")

        self.box = Poly3DCollection([np.zeros((4, 3))] * 6, facecolors=_FACE_COLORS, edgecolors="k",
                                    linewidths=0.8, alpha=0.7)
        ax.add_collection3d(self.box)
        self.axis_lines = [ax.plot([0, 0], [0, 0], [0, 0], color=c, lw=3)[0] for c in AXIS_COLORS]
        self.axis_txt = [ax.text(0, 0, 0, n, color=c, fontsize=11, fontweight="bold")
                         for n, c in zip("xyz", AXIS_COLORS)]
        (self.accel_line,) = ax.plot([0, 0], [0, 0], [0, 0], color="#ff7f0e", lw=6, alpha=0.55,
                                     solid_capstyle="round")
        (self.trail_line,) = ax.plot([], [], [], color="k", lw=1.2, alpha=0.8)
        self.fig3d.tight_layout()
        self._redraw_scene()

    def _build_plots(self) -> None:
        f = self.figts
        # Four rows: sensors, attitude, then external-disturbance (gust) flag for gate checks.
        self.ts_axes = f.subplots(4, 1, sharex=True,
                                  gridspec_kw={"height_ratios": [3, 3, 3, 1.2]})
        f.subplots_adjust(left=0.14, right=0.97, top=0.97, bottom=0.08, hspace=0.15)
        for a, lab in zip(self.ts_axes,
                          ("accel [g]", "gyro [deg/s]", "truth attitude [deg]", "ext. disturb.")):
            a.set_ylabel(lab)
            a.grid(alpha=0.3)
        self.ts_axes[3].set_xlabel("t [s]")
        self.ts_axes[3].set_ylim(-0.05, 1.05)
        self.ts_axes[3].set_yticks([0, 1])
        self.cursors = [a.axvline(0, color="k", lw=1, animated=True) for a in self.ts_axes]
        self.canvasts.mpl_connect("draw_event", self._on_ts_draw)

    # ------------------------------------------------------------ data load
    def _open_csv(self) -> None:
        init = Path(__file__).resolve().parent.parent / "output"
        path = filedialog.askopenfilename(title="Open imu.csv", initialdir=init if init.exists() else None,
                                          filetypes=[("IMU CSV", "*.csv"), ("All files", "*.*")])
        if path:
            self.load(path)

    def load(self, path: str | Path) -> None:
        try:
            ds = load_csv(path)
        except Exception as exc:  # noqa: BLE001 - show any parse problem to the user
            messagebox.showerror("Load failed", f"{path}\n\n{exc}")
            return
        self.ds = ds
        self.frame = ds.meta.get("body_frame", "flu")
        self.att_rad = np.deg2rad(ds.att_deg)
        self.playing = False
        self.play_btn.config(text="Play")
        self._t_now = float(ds.t_s[0])
        self.slider.config(from_=float(ds.t_s[0]), to=float(ds.t_s[-1]))
        self.root.title(f"IMU hover viewer - {ds.meta.get('scenario', Path(path).parent.name)} "
                        f"({self.frame.upper()} body, NWU world)")

        for a in self.ts_axes:
            for line in list(a.lines):
                if line not in self.cursors:
                    line.remove()
        t = ds.t_s
        for k, c in enumerate(AXIS_COLORS):
            self.ts_axes[0].plot(t, ds.accel_g[:, k], color=c, lw=0.8, label="xyz"[k])
            self.ts_axes[1].plot(t, ds.gyro_dps[:, k], color=c, lw=0.8, label="xyz"[k])
        for k, (c, n) in enumerate(zip(("#d62728", "#2ca02c", "#9467bd"), ("roll", "pitch", "yaw"))):
            self.ts_axes[2].plot(t, ds.att_deg[:, k], color=c, lw=1.0, label=n)
        # Step plot so edges line up with scheduled external disturbance (gust) windows.
        self.ts_axes[3].step(t, ds.disturbance_active, where="post", color="#333333",
                             lw=1.2, label="gust active")
        for a in self.ts_axes[:3]:
            a.legend(loc="upper right", ncol=3, fontsize=8)
            a.relim()
            a.autoscale_view()
        self.ts_axes[3].legend(loc="upper right", fontsize=8)
        self.ts_axes[3].set_ylim(-0.05, 1.05)
        for a in self.ts_axes:
            a.set_xlim(t[0], t[-1])
        self.canvasts.draw()
        self._seek(self._t_now)
        self.status.config(text=f"Loaded {Path(path)}  |  {len(t)} samples @ "
                                f"{ds.meta.get('sample_rate_hz', 1 / np.mean(np.diff(t))):.4g} Hz")

    # --------------------------------------------------------------- generate
    def _generate_dialog(self) -> None:
        path = filedialog.askopenfilename(title="Pick scenario JSON", initialdir=SCENARIO_DIR,
                                          filetypes=[("Scenario", "*.json")])
        if not path:
            return
        self.gen_btn.config(state="disabled")
        self.status.config(text=f"Generating from {Path(path).name} …")

        def work() -> None:
            try:
                from .generator import generate
                from .scenario import Scenario
                sc = Scenario.from_json(path)
                out = Path(__file__).resolve().parent.parent / "output" / sc.name
                self._gen_queue.put(("ok", generate(sc).save(out)))
            except Exception as exc:  # noqa: BLE001
                self._gen_queue.put(("err", exc))

        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- playback
    def _toggle_play(self) -> None:
        if self.ds is None:
            return
        if not self.playing and self._t_now >= self.ds.t_s[-1] - 1e-9:
            self._t_now = float(self.ds.t_s[0])
        self.playing = not self.playing
        self.play_btn.config(text="Pause" if self.playing else "Play")
        self._last_tick = time.perf_counter()

    def _speed(self) -> float:
        return float(self.speed_var.get().rstrip("x"))

    def _on_slider(self, value: str) -> None:
        if self._updating_slider or self.ds is None:
            return
        self._t_now = float(value)
        self._apply_time()

    def _seek(self, t: float) -> None:
        self._t_now = t
        self._apply_time()

    def _tick(self) -> None:
        # Poll results from the generator thread (Tk widgets must only be touched here).
        try:
            kind, payload = self._gen_queue.get_nowait()
            self.gen_btn.config(state="normal")
            if kind == "ok":
                self.load(payload)
            else:
                self.status.config(text="")
                messagebox.showerror("Generation failed", str(payload))
        except queue.Empty:
            pass

        now = time.perf_counter()
        if self.playing and self.ds is not None:
            self._t_now += (now - self._last_tick) * self._speed()
            if self._t_now >= self.ds.t_s[-1]:
                self._t_now = float(self.ds.t_s[-1])
                self.playing = False
                self.play_btn.config(text="Play")
            self._apply_time()
        self._last_tick = now
        self.root.after(40, self._tick)

    def _apply_time(self) -> None:
        if self.ds is None:
            return
        self.idx = int(np.clip(np.searchsorted(self.ds.t_s, self._t_now), 0, len(self.ds.t_s) - 1))
        self._updating_slider = True
        self.slider.set(self._t_now)
        self._updating_slider = False
        self._redraw_scene()
        self._update_cursor()

    # ----------------------------------------------------------------- drawing
    def _pose(self, idx: np.ndarray | int) -> np.ndarray:
        """Sensor axes in NWU for sample(s) `idx`, with roll/pitch exaggeration applied."""
        k = float(self.exag_var.get()) if self._exag_ok() else 1.0
        a = self.att_rad[idx]
        return frames.sensor_axes_in_nwu(k * a[..., 0], k * a[..., 1], a[..., 2], self.frame)

    def _exag_ok(self) -> bool:
        try:
            return float(self.exag_var.get()) > 0
        except (tk.TclError, ValueError):
            return False

    def _redraw_scene(self) -> None:
        self.grav_line.set_visible(self.grav_var.get())
        self.grav_txt.set_visible(self.grav_var.get())
        if self.ds is None:
            self.canvas3d.draw_idle()
            return
        M = self._pose(self.idx)                       # columns = sensor axes in NWU
        verts = (_CORNERS @ M.T)                       # corners are in sensor coordinates
        self.box.set_verts([verts[list(f)] for f in _FACES])
        for i in range(3):
            tip = M[:, i] * 1.0
            self.axis_lines[i].set_data_3d([0, tip[0]], [0, tip[1]], [0, tip[2]])
            lab = M[:, i] * 1.12
            self.axis_txt[i].set_position_3d((lab[0], lab[1], lab[2]))

        f_nwu = M @ self.ds.accel_g[self.idx]          # measured specific force, in g
        show_a = self.accel_var.get()
        self.accel_line.set_visible(show_a)
        self.accel_line.set_data_3d([0, f_nwu[0]], [0, f_nwu[1]], [0, f_nwu[2]])

        if self.trail_var.get():
            t = self.ds.t_s
            lo = int(np.searchsorted(t, t[self.idx] - TRAIL_SECONDS))
            window = np.arange(lo, self.idx + 1)
            tip = self._pose(window)[:, :, 2]          # body-Z tip over time, shape (n,3)
            self.trail_line.set_data_3d(tip[:, 0], tip[:, 1], tip[:, 2])
        else:
            self.trail_line.set_data_3d([], [], [])

        r, p, y = self.ds.att_deg[self.idx]
        a = self.ds.accel_g[self.idx]
        w = self.ds.gyro_dps[self.idx]
        dist = int(self.ds.disturbance_active[self.idx] > 0.5)
        self.info.config(text=(f"truth rpy [deg] {r:+7.2f} {p:+7.2f} {y:+8.2f} | "
                               f"accel [g] {a[0]:+6.3f} {a[1]:+6.3f} {a[2]:+6.3f} (|f|={np.linalg.norm(a):.3f}) | "
                               f"gyro [dps] {w[0]:+7.2f} {w[1]:+7.2f} {w[2]:+7.2f} | "
                               f"disturbance={dist}"))
        self.time_lbl.config(text=f"t = {self.ds.t_s[self.idx]:7.3f} s")
        self.canvas3d.draw_idle()

    def _on_ts_draw(self, _event) -> None:
        # Cache the static plots; only the cursors are redrawn on each tick (blitting).
        self._bg = self.canvasts.copy_from_bbox(self.figts.bbox)
        for c in self.cursors:
            c.axes.draw_artist(c)

    def _update_cursor(self) -> None:
        if self.ds is None or self._bg is None:
            return
        t = float(self.ds.t_s[self.idx])
        self.canvasts.restore_region(self._bg)
        for c in self.cursors:
            c.set_xdata([t, t])
            c.axes.draw_artist(c)
        self.canvasts.blit(self.figts.bbox)

    # ---------------------------------------------------------------- snapshot
    def snapshot(self, path: str | Path, t: float) -> None:
        """Save a side-by-side PNG of both panels at time `t` (for docs / headless checks)."""
        from PIL import Image

        self._seek(t)
        self.root.update()
        # The cursor is an animated artist, so draw it explicitly for the static export.
        for c in self.cursors:
            c.set_animated(False)
            c.set_xdata([self.ds.t_s[self.idx]] * 2)
        bufs = []
        for fig in (self.fig3d, self.figts):
            b = io.BytesIO()
            fig.savefig(b, format="png", dpi=100)
            b.seek(0)
            bufs.append(Image.open(b).convert("RGB"))
        for c in self.cursors:
            c.set_animated(True)
        h = max(i.height for i in bufs)
        out = Image.new("RGB", (sum(i.width for i in bufs), h), "white")
        x = 0
        for im in bufs:
            out.paste(im, (x, 0))
            x += im.width
        out.save(path)


def run_viewer(csv_path: Optional[str | Path] = None, snapshot: Optional[str] = None,
               snapshot_time: float = 0.0) -> None:
    root = tk.Tk()
    app = ViewerApp(root)
    if csv_path is not None:
        app.load(csv_path)
    if snapshot:
        root.update()
        app.snapshot(snapshot, snapshot_time)
        root.destroy()
        print(f"Saved {snapshot}")
        return
    root.mainloop()
