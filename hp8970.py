"""
HP8970A/B + HP8971C Measurement Suite
Prologix GPIB-USB, no VISA

"""

from __future__ import annotations

import csv
import json
import math
import queue
import re
import threading
import time
from dataclasses import dataclass, asdict, field
from datetime import datetime
from pathlib import Path
from typing import Optional, List, Tuple, Dict, Any

import serial
import serial.tools.list_ports
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


# -------------------------------------------------
# Helpers
# -------------------------------------------------

def now_iso() -> str:
    return datetime.now().isoformat(timespec="seconds")


def try_parse_floats(text: str) -> List[float]:
    nums = re.findall(r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?", text)
    out: List[float] = []
    for n in nums:
        try:
            out.append(float(n))
        except Exception:
            pass
    return out


def sanitize_line_endings(s: str) -> str:
    return s.replace("\r\n", "\n").replace("\r", "\n")


def rss(*vals: float) -> float:
    return math.sqrt(sum(v * v for v in vals))


def mean_std(vals: List[float]) -> Tuple[Optional[float], Optional[float]]:
    if not vals:
        return None, None
    m = sum(vals) / len(vals)
    if len(vals) < 2:
        return m, 0.0
    v = sum((x - m) ** 2 for x in vals) / (len(vals) - 1)
    return m, math.sqrt(v)


def build_frequency_points(start_freq_mhz: float, stop_freq_mhz: float, step_freq_mhz: float) -> list[float]:
    if step_freq_mhz <= 0:
        raise ValueError("Step frequency must be > 0 MHz")
    if stop_freq_mhz < start_freq_mhz:
        raise ValueError("Stop frequency must be >= start frequency")

    points = [float(start_freq_mhz)]
    freq = float(start_freq_mhz) + float(step_freq_mhz)
    eps = abs(step_freq_mhz) * 1e-9 + 1e-12

    while freq < (float(stop_freq_mhz) - eps):
        points.append(freq)
        freq += float(step_freq_mhz)

    if abs(points[-1] - float(stop_freq_mhz)) > eps:
        points.append(float(stop_freq_mhz))

    return points


def fmt_mhz_code(x: float) -> str:
    if abs(x - round(x)) < 1e-9:
        return str(int(round(x)))
    return f"{x:.6f}".rstrip("0").rstrip(".")


def to_float_or_none(s: str) -> Optional[float]:
    s = (s or "").strip()
    if s == "":
        return None
    try:
        return float(s)
    except Exception:
        return None


def hex_to_rgb01(h: str) -> tuple[float, float, float]:
    h = h.lstrip("#")
    return tuple(int(h[i:i+2], 16)/255.0 for i in (0, 2, 4))

def rgb01_to_hex(rgb: tuple[float, float, float]) -> str:
    return "#{:02x}{:02x}{:02x}".format(
        max(0, min(255, int(round(rgb[0]*255)))),
        max(0, min(255, int(round(rgb[1]*255)))),
        max(0, min(255, int(round(rgb[2]*255)))),
    )

def blend_hex(c1: str, c2: str, t: float) -> str:
    a = hex_to_rgb01(c1)
    b = hex_to_rgb01(c2)
    out = tuple((1-t)*x + t*y for x, y in zip(a, b))
    return rgb01_to_hex(out)

def lighten_hex(c: str, t: float = 0.35) -> str:
    return blend_hex(c, "#ffffff", t)

def darken_hex(c: str, t: float = 0.15) -> str:
    return blend_hex(c, "#000000", t)

def default_palette() -> list[str]:
    # Tableau-like palette with good separation for multiple files
    return [
        "#1f77b4",  # blue
        "#d62728",  # red
        "#2ca02c",  # green
        "#9467bd",  # purple
        "#ff7f0e",  # orange
        "#17becf",  # cyan
        "#8c564b",  # brown
        "#e377c2",  # pink
        "#7f7f7f",  # gray
        "#bcbd22",  # olive
    ]


# -------------------------------------------------
# Tooltips
# -------------------------------------------------

class ToolTip:
    def __init__(self, widget, text: str, wrap: int = 420):
        self.widget = widget
        self.text = text
        self.wrap = wrap
        self.tip = None
        widget.bind("<Enter>", self.show, add=True)
        widget.bind("<Leave>", self.hide, add=True)

    def show(self, _evt=None):
        if self.tip or not self.text:
            return
        x = self.widget.winfo_rootx() + 18
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        lbl = tk.Label(
            self.tip,
            text=self.text,
            justify="left",
            background="#ffffe0",
            relief="solid",
            borderwidth=1,
            padx=8,
            pady=6,
            wraplength=self.wrap,
        )
        lbl.pack()

    def hide(self, _evt=None):
        if self.tip:
            try:
                self.tip.destroy()
            except Exception:
                pass
            self.tip = None


# -------------------------------------------------
# Models
# -------------------------------------------------

@dataclass
class PrologixSettings:
    port: str = ""
    baudrate: int = 115200
    serial_timeout_s: float = 5.0
    prologix_read_tmo_ms: int = 3000
    debug: bool = True


@dataclass
class DeviceProfile:
    name: str = "HP8970"
    gpib_addr: int = 8


@dataclass
class HPConfig:
    mode_code: str = "E0"
    corrected_code: str = "M2"
    nf_format_code: str = "N0"
    resolution_code: str = "X0"
    average_code: str = "F3"
    output_code: str = "H1"

    use_8971c: bool = False
    testset_code: str = "TE"
    sideband_code: str = "B4"
    lo_prog_code: str = "J2"
    microwave_extra_codes: str = ""

    start_mhz: float = 300.0
    stop_mhz: float = 1300.0
    step_mhz: float = 100.0

    auto_calibrate_in_run: bool = False
    ca_wait_s: float = 20.0
    settle_after_freq_s: float = 3.0
    read_retries: int = 4
    retry_pause_s: float = 0.5
    dummy_first_read: bool = True

    tcold_k: float = 290.0
    send_tcold_in_setup: bool = False
    tcold_cmd_template: str = "LT{K:.0f}"


@dataclass
class AccuracyModel:
    enr_unc_db: float = 0.10
    mismatch_unc_db: float = 0.20
    inst_nf_unc_db: float = 0.25
    inst_gain_unc_db: float = 0.45
    include_nf2_effect: bool = False
    nf2_db: float = 0.0
    nf2_scale_db_at_0: float = 0.0
    k_sigma: float = 1.0

    def estimate_point_unc(self, gain_db: Optional[float], nf_db: Optional[float]) -> Tuple[Optional[float], Optional[float]]:
        # NF2 deliberately disabled in this version.
        # Only source/instrument uncertainty terms are used.
        u_gain = rss(self.mismatch_unc_db, self.inst_gain_unc_db) * self.k_sigma
        if gain_db is None or nf_db is None:
            return u_gain, None
        u_nf = rss(self.enr_unc_db, self.mismatch_unc_db, self.inst_nf_unc_db) * self.k_sigma
        return u_gain, u_nf


@dataclass
class ENRPoint:
    freq_mhz: float
    enr_db: float


@dataclass
class ENRProfile:
    name: str = "Default ENR"
    file_path: str = ""
    points: List[ENRPoint] = field(default_factory=list)
    send_template: str = "EN{F:.0f}MZ{ENR:.2f}DB"
    send_in_setup: bool = False


@dataclass
class MeasurementPoint:
    freq_hz: float
    gain_db: Optional[float]
    nf_db: Optional[float]
    raw: str
    tcold_k: Optional[float] = None
    unc_gain_db: Optional[float] = None
    unc_nf_db: Optional[float] = None


@dataclass
class OverlayDataset:
    label: str
    xs_hz: List[float]
    gains: List[Optional[float]]
    nfs: List[Optional[float]]
    tcold: List[Optional[float]]
    unc_gain: List[Optional[float]]
    unc_nf: List[Optional[float]]


@dataclass
class AppConfig:
    prologix: PrologixSettings = field(default_factory=PrologixSettings)
    dev_8970: DeviceProfile = field(default_factory=DeviceProfile)
    hp: HPConfig = field(default_factory=HPConfig)
    accuracy: AccuracyModel = field(default_factory=AccuracyModel)
    enr_profiles: List[ENRProfile] = field(default_factory=lambda: [ENRProfile()])
    active_enr_profile: int = 0

    def to_json(self) -> str:
        return json.dumps(asdict(self), indent=2)

    @staticmethod
    def from_dict(d: Dict[str, Any]) -> "AppConfig":
        cfg = AppConfig()
        if "prologix" in d:
            cfg.prologix = PrologixSettings(**d["prologix"])
        if "dev_8970" in d:
            cfg.dev_8970 = DeviceProfile(**d["dev_8970"])
        if "hp" in d:
            cfg.hp = HPConfig(**d["hp"])
        if "accuracy" in d:
            cfg.accuracy = AccuracyModel(**d["accuracy"])
        if "enr_profiles" in d:
            cfg.enr_profiles = []
            for p in d["enr_profiles"]:
                pts = [ENRPoint(**pp) for pp in p.get("points", [])]
                cfg.enr_profiles.append(ENRProfile(
                    name=p.get("name", "ENR"),
                    file_path=p.get("file_path", ""),
                    points=pts,
                    send_template=p.get("send_template", "EN{F:.0f}MZ{ENR:.2f}DB"),
                    send_in_setup=bool(p.get("send_in_setup", False)),
                ))
            if not cfg.enr_profiles:
                cfg.enr_profiles = [ENRProfile()]
        cfg.active_enr_profile = max(0, min(int(d.get("active_enr_profile", 0)), len(cfg.enr_profiles) - 1))
        return cfg


# -------------------------------------------------
# Prologix / Instrument
# -------------------------------------------------

class HP8970Prologix:
    def __init__(
        self,
        com_port: str,
        gpib_addr: int,
        baudrate: int = 115200,
        serial_timeout_s: float = 5.0,
        prologix_read_tmo_ms: int = 3000,
        debug: bool = True,
    ) -> None:
        self.com_port = com_port
        self.gpib_addr = int(gpib_addr)
        self.baudrate = baudrate
        self.serial_timeout_s = serial_timeout_s
        self.prologix_read_tmo_ms = max(1, min(int(prologix_read_tmo_ms), 3000))
        self.debug = debug

        self.ser = serial.Serial(
            port=self.com_port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.serial_timeout_s,
            write_timeout=self.serial_timeout_s,
        )

        self._flush_buffers()
        self._configure_prologix()

    def close(self) -> None:
        if getattr(self, "ser", None) is not None and self.ser.is_open:
            self.ser.close()

    def _flush_buffers(self) -> None:
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def _write_usb_line(self, line: str) -> None:
        if self.debug:
            print(f"USB TX: {line}")
        self.ser.write((line + "\n").encode("ascii", errors="replace"))
        self.ser.flush()

    def _read_usb_until_lf(self) -> str:
        raw = self.ser.read_until(b"\n")
        if not raw:
            raise TimeoutError("Timeout waiting for response from Prologix/instrument")
        text = raw.decode("ascii", errors="replace").strip()
        if self.debug:
            print(f"USB RX: {text}")
        return text

    def _prologix_cmd(self, cmd: str, sleep_s: float = 0.0) -> None:
        self._write_usb_line(cmd)
        if sleep_s > 0:
            time.sleep(sleep_s)

    def _configure_prologix(self) -> None:
        self._prologix_cmd("++mode 1", 0.1)
        self._prologix_cmd("++auto 0", 0.1)
        self._prologix_cmd(f"++addr {self.gpib_addr}", 0.1)
        self._prologix_cmd("++eoi 1", 0.1)
        self._prologix_cmd("++eos 3", 0.1)
        self._prologix_cmd(f"++read_tmo_ms {self.prologix_read_tmo_ms}", 0.1)
        self._prologix_cmd("++eot_enable 1", 0.1)
        self._prologix_cmd("++eot_char 10", 0.1)
        self._prologix_cmd("++ifc", 0.2)
        self._prologix_cmd("++clr", 0.2)
        self._flush_buffers()

    def write_instrument(self, cmd: str, sleep_s: float = 0.0) -> None:
        if self.debug:
            print(f"GPIB TX @{self.gpib_addr}: {cmd}")
        self._write_usb_line(cmd)
        if sleep_s > 0:
            time.sleep(sleep_s)

    def read_instrument(self) -> str:
        self._prologix_cmd("++read eoi")
        return self._read_usb_until_lf()

    def ask_after_write(self, cmd: str, sleep_s: float = 0.0) -> str:
        self.write_instrument(cmd, sleep_s=sleep_s)
        return self.read_instrument()

    def set_freq_mhz(self, freq_mhz: float) -> None:
        self.write_instrument(f"FR{fmt_mhz_code(freq_mhz)}MZ")

    def initialize_one_by_one(self, cfg: HPConfig, enr_profile: Optional[ENRProfile] = None) -> None:
        self.set_freq_mhz(cfg.start_mhz)
        time.sleep(0.5)

        for cmd in [cfg.mode_code, cfg.corrected_code, cfg.nf_format_code, cfg.resolution_code, cfg.average_code, cfg.output_code]:
            if cmd:
                self.write_instrument(cmd, sleep_s=0.5)

        if cfg.use_8971c:
            for cmd in [cfg.testset_code, cfg.sideband_code, cfg.lo_prog_code]:
                if cmd:
                    self.write_instrument(cmd, sleep_s=0.2)
            if cfg.microwave_extra_codes.strip():
                for tok in cfg.microwave_extra_codes.split():
                    self.write_instrument(tok, sleep_s=0.2)

        if cfg.send_tcold_in_setup:
            try:
                self.write_instrument(cfg.tcold_cmd_template.format(K=cfg.tcold_k), sleep_s=0.2)
            except Exception:
                pass

        if enr_profile is not None and enr_profile.send_in_setup and enr_profile.points:
            for pt in sorted(enr_profile.points, key=lambda x: x.freq_mhz):
                self.write_instrument(enr_profile.send_template.format(F=pt.freq_mhz, F_mhz=pt.freq_mhz, ENR=pt.enr_db), sleep_s=0.02)

        self.set_freq_mhz(cfg.start_mhz)
        time.sleep(1.5)

    def manual_ca(self, wait_s: float) -> None:
        self.write_instrument("CA")
        time.sleep(max(0.2, float(wait_s)))

    def get_data(self, retries: int = 3, retry_pause_s: float = 0.5) -> Tuple[str, Optional[float], Optional[float], Optional[float]]:
        last_raw = ""
        for _ in range(retries):
            try:
                self._flush_buffers()
                answer = sanitize_line_endings(self.ask_after_write("T2")).strip()
                last_raw = answer
                parts = [p.strip() for p in last_raw.split(",")]
                if len(parts) < 3:
                    raise ValueError(f"Unexpected response: {last_raw!r}")
                freq_hz = float(parts[0])
                gain_db = float(parts[1])
                nf_db = float(parts[2])
                return last_raw, freq_hz, gain_db, nf_db
            except Exception:
                time.sleep(retry_pause_s)
        return last_raw, None, None, None


# -------------------------------------------------
# File I/O
# -------------------------------------------------

def save_enr_file(path: Path, points: List[ENRPoint]) -> None:
    with path.open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["frequency_mhz", "enr_db"])
        for p in sorted(points, key=lambda x: x.freq_mhz):
            w.writerow([f"{p.freq_mhz:.12g}", f"{p.enr_db:.12g}"])


def load_enr_file(path: Path) -> List[ENRPoint]:
    with path.open("r", encoding="utf-8", newline="") as fp:
        rows = [r for r in csv.reader(fp) if any(c.strip() for c in r)]
    if not rows:
        raise ValueError("Tom ENR-fil")
    start = 0
    if "freq" in ",".join(c.strip().lower() for c in rows[0]):
        start = 1
    pts: List[ENRPoint] = []
    for r in rows[start:]:
        if len(r) < 2:
            continue
        try:
            pts.append(ENRPoint(freq_mhz=float(r[0].strip()), enr_db=float(r[1].strip())))
        except Exception:
            continue
    if not pts:
        raise ValueError("Fant ingen ENR-punkter")
    return pts


def save_run_csv(path: Path, points: List[MeasurementPoint]) -> None:
    with path.open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["frequency_mhz", "gain_db", "nf_db", "tcold_k", "unc_gain_db", "unc_nf_db"])
        for pt in points:
            w.writerow([
                f"{pt.freq_hz/1e6:.12g}",
                "" if pt.gain_db is None else f"{pt.gain_db:.12g}",
                "" if pt.nf_db is None else f"{pt.nf_db:.12g}",
                "" if pt.tcold_k is None else f"{pt.tcold_k:.12g}",
                "" if pt.unc_gain_db is None else f"{pt.unc_gain_db:.12g}",
                "" if pt.unc_nf_db is None else f"{pt.unc_nf_db:.12g}",
            ])


def load_run_csv(path: Path) -> OverlayDataset:
    xs, gains, nfs, tc, ug, un = [], [], [], [], [], []
    with path.open("r", encoding="utf-8", newline="") as fp:
        rows = [r for r in csv.reader(fp) if any(c.strip() for c in r)]
    if not rows:
        raise ValueError("Tom fil")
    start = 0
    freq_is_mhz = True
    header = ",".join(c.strip().lower() for c in rows[0])
    if "freq" in header:
        start = 1
        if "frequency_hz" in header:
            freq_is_mhz = False
        else:
            freq_is_mhz = True
    for r in rows[start:]:
        if len(r) < 3:
            continue
        try:
            f = float(r[0].strip())
            xs.append(f * 1e6 if freq_is_mhz else f)
        except Exception:
            continue
        gains.append(to_float_or_none(r[1]))
        nfs.append(to_float_or_none(r[2]))
        tc.append(to_float_or_none(r[3]) if len(r) > 3 else None)
        ug.append(to_float_or_none(r[4]) if len(r) > 4 else None)
        un.append(to_float_or_none(r[5]) if len(r) > 5 else None)
    return OverlayDataset(path.name, xs, gains, nfs, tc, ug, un)


# -------------------------------------------------
# App
# -------------------------------------------------

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("HP8970A/B + HP8971C Suite")
        self.geometry("1320x960")
        self.minsize(1100, 760)

        self.cfg = AppConfig()
        self.meter: Optional[HP8970Prologix] = None
        self.results: List[MeasurementPoint] = []
        self.overlays: List[OverlayDataset] = []
        self._raw_map: Dict[str, str] = {}
        self.uiq: "queue.Queue[Tuple[str, str]]" = queue.Queue()
        self.stop_event = threading.Event()

        self._build_ui()
        self.after(60, self._drain_queue)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------- helpers ----------
    def log(self, direction: str, text: str):
        self.txt_console.insert("end", f"[{now_iso()}] {direction}: {text}\n")
        self.txt_console.see("end")

    def active_enr_profile(self) -> ENRProfile:
        idx = max(0, min(self.cfg.active_enr_profile, len(self.cfg.enr_profiles) - 1))
        self.cfg.active_enr_profile = idx
        return self.cfg.enr_profiles[idx]

    def enr_profile_names(self) -> List[str]:
        return [p.name for p in self.cfg.enr_profiles]

    def refresh_cfg(self):
        self.txt_cfg.delete("1.0", "end")
        self.txt_cfg.insert("end", self.cfg.to_json())

    def apply_ui_to_cfg(self):
        self.cfg.prologix.port = self.var_port.get().strip()
        self.cfg.prologix.baudrate = int(self.var_baud.get())
        self.cfg.dev_8970.gpib_addr = int(self.var_addr.get())

        hp = self.cfg.hp
        hp.average_code = self.var_avg.get().strip() or "F3"
        hp.start_mhz = float(self.var_start.get())
        hp.stop_mhz = float(self.var_stop.get())
        hp.step_mhz = float(self.var_step.get())
        hp.auto_calibrate_in_run = bool(self.var_auto_ca.get())
        hp.ca_wait_s = float(self.var_ca_wait.get())
        hp.settle_after_freq_s = float(self.var_settle_freq.get())
        hp.read_retries = int(self.var_retries.get())
        hp.retry_pause_s = float(self.var_retry_pause.get())
        hp.dummy_first_read = bool(self.var_dummy.get())
        hp.use_8971c = bool(self.var_use_8971.get())
        hp.microwave_extra_codes = self.var_extra.get()

        acc = self.cfg.accuracy
        acc.enr_unc_db = float(self.var_acc_enr.get())
        acc.mismatch_unc_db = float(self.var_acc_mm.get())
        acc.inst_nf_unc_db = float(self.var_acc_nf.get())
        acc.inst_gain_unc_db = float(self.var_acc_g.get())
        acc.include_nf2_effect = bool(self.var_acc_nf2_on.get())
        acc.nf2_db = float(self.var_acc_nf2.get())
        acc.nf2_scale_db_at_0 = float(self.var_acc_nf2s.get())
        acc.k_sigma = float(self.var_acc_k.get())

        hp.tcold_k = float(self.var_tcold.get())
        hp.tcold_cmd_template = self.var_tcold_tpl.get().strip() or "LT{K:.0f}"
        hp.send_tcold_in_setup = bool(self.var_tcold_setup.get())

    # ---------- UI ----------
    def _build_ui(self):
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        nb = ttk.Notebook(self)
        nb.grid(row=0, column=0, sticky="nsew")

        self.tab_conn = ttk.Frame(nb)
        self.tab_meas = ttk.Frame(nb)
        self.tab_plot = ttk.Frame(nb)
        self.tab_acc = ttk.Frame(nb)
        self.tab_enr = ttk.Frame(nb)
        self.tab_cfg = ttk.Frame(nb)

        nb.add(self.tab_conn, text="Tilkobling")
        nb.add(self.tab_meas, text="Måling")
        nb.add(self.tab_plot, text="Plot + overlay")
        nb.add(self.tab_acc, text="Accuracy + Tcold")
        nb.add(self.tab_enr, text="ENR")
        nb.add(self.tab_cfg, text="Konfig")

        self._build_tab_conn()
        self._build_tab_meas()
        self._build_tab_plot()
        self._build_tab_acc()
        self._build_tab_enr()
        self._build_tab_cfg()

    def _build_tab_conn(self):
        f = self.tab_conn
        for i in range(6):
            f.columnconfigure(i, weight=1)
        f.rowconfigure(3, weight=1)

        lf = ttk.LabelFrame(f, text="Prologix / GPIB")
        lf.grid(row=0, column=0, columnspan=6, sticky="ew", padx=10, pady=10)
        lf.columnconfigure(1, weight=1)

        ttk.Label(lf, text="Port:").grid(row=0, column=0, sticky="w", padx=6, pady=6)
        self.var_port = tk.StringVar(value=self.cfg.prologix.port)
        self.cmb_ports = ttk.Combobox(lf, textvariable=self.var_port, values=[p.device for p in serial.tools.list_ports.comports()])
        self.cmb_ports.grid(row=0, column=1, sticky="ew", padx=6, pady=6)

        ttk.Label(lf, text="Baud:").grid(row=0, column=2, sticky="e", padx=6, pady=6)
        self.var_baud = tk.IntVar(value=self.cfg.prologix.baudrate)
        ttk.Entry(lf, textvariable=self.var_baud, width=10).grid(row=0, column=3, sticky="w", padx=6, pady=6)

        ttk.Label(lf, text="GPIB addr:").grid(row=0, column=4, sticky="e", padx=6, pady=6)
        self.var_addr = tk.IntVar(value=self.cfg.dev_8970.gpib_addr)
        ttk.Entry(lf, textvariable=self.var_addr, width=10).grid(row=0, column=5, sticky="w", padx=6, pady=6)

        btns = ttk.Frame(f)
        btns.grid(row=1, column=0, columnspan=6, sticky="ew", padx=10, pady=(0, 10))
        self.btn_connect = ttk.Button(btns, text="Koble til", command=self._connect)
        self.btn_disconnect = ttk.Button(btns, text="Koble fra", command=self._disconnect, state="disabled")
        self.lbl_conn = ttk.Label(btns, text="Ikke tilkoblet")
        self.btn_connect.grid(row=0, column=0, padx=6)
        self.btn_disconnect.grid(row=0, column=1, padx=6)
        self.lbl_conn.grid(row=0, column=2, padx=6)

        helpf = ttk.LabelFrame(f, text="Hurtighjelp")
        helpf.grid(row=2, column=0, columnspan=6, sticky="ew", padx=10, pady=(0, 10))
        ttk.Label(
            helpf,
            text=(
                "Denne versjonen bruker eksplisitt sweep-logikk:\n"
                "• kommandoer sendes én og én\n"
                "• eksplisitt frekvensliste med start og stopp\n"
                "• dummy-read på første punkt\n"
                "• hvert punkt måles med FR...MZ og T2/read"
            ),
            justify="left",
        ).grid(row=0, column=0, sticky="w", padx=8, pady=6)

        con = ttk.LabelFrame(f, text="Konsoll")
        con.grid(row=3, column=0, columnspan=6, sticky="nsew", padx=10, pady=(0, 10))
        con.columnconfigure(0, weight=1)
        con.rowconfigure(0, weight=1)
        self.txt_console = tk.Text(con, wrap="none")
        self.txt_console.grid(row=0, column=0, sticky="nsew")
        ysb = ttk.Scrollbar(con, orient="vertical", command=self.txt_console.yview)
        self.txt_console.configure(yscrollcommand=ysb.set)
        ysb.grid(row=0, column=1, sticky="ns")

    def _build_tab_meas(self):
        f = self.tab_meas
        for i in range(12):
            f.columnconfigure(i, weight=1)
        f.rowconfigure(2, weight=1)

        top = ttk.LabelFrame(f, text="Måleoppsett")
        top.grid(row=0, column=0, columnspan=12, sticky="ew", padx=10, pady=10)

        hp = self.cfg.hp
        self.var_start = tk.DoubleVar(value=hp.start_mhz)
        self.var_stop = tk.DoubleVar(value=hp.stop_mhz)
        self.var_step = tk.DoubleVar(value=hp.step_mhz)
        self.var_avg = tk.StringVar(value=hp.average_code)
        self.var_auto_ca = tk.BooleanVar(value=hp.auto_calibrate_in_run)
        self.var_ca_wait = tk.DoubleVar(value=hp.ca_wait_s)
        self.var_settle_freq = tk.DoubleVar(value=hp.settle_after_freq_s)
        self.var_retries = tk.IntVar(value=hp.read_retries)
        self.var_retry_pause = tk.DoubleVar(value=hp.retry_pause_s)
        self.var_dummy = tk.BooleanVar(value=hp.dummy_first_read)
        self.var_use_8971 = tk.BooleanVar(value=hp.use_8971c)
        self.var_extra = tk.StringVar(value=hp.microwave_extra_codes or "TE B4 J2")

        ttk.Label(top, text="Start (MHz):").grid(row=0, column=0, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_start, width=10).grid(row=0, column=1, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Stop (MHz):").grid(row=0, column=2, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_stop, width=10).grid(row=0, column=3, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Step (MHz):").grid(row=0, column=4, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_step, width=10).grid(row=0, column=5, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Avg code:").grid(row=0, column=6, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_avg, width=10).grid(row=0, column=7, padx=6, pady=6, sticky="w")

        ttk.Checkbutton(top, text="Auto CA i run", variable=self.var_auto_ca).grid(row=1, column=0, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="CA vent (s):").grid(row=1, column=1, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_ca_wait, width=10).grid(row=1, column=2, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Settle after freq (s):").grid(row=1, column=3, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_settle_freq, width=10).grid(row=1, column=4, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Read retries:").grid(row=1, column=5, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_retries, width=10).grid(row=1, column=6, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Retry pause (s):").grid(row=1, column=7, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_retry_pause, width=10).grid(row=1, column=8, padx=6, pady=6, sticky="w")
        ttk.Checkbutton(top, text="Dummy read første punkt", variable=self.var_dummy).grid(row=1, column=9, padx=6, pady=6, sticky="w")

        ttk.Checkbutton(top, text="Bruk 8971C-koder", variable=self.var_use_8971).grid(row=2, column=0, padx=6, pady=6, sticky="w")
        ttk.Label(top, text="Ekstra enkeltkoder:").grid(row=2, column=1, padx=6, pady=6, sticky="e")
        ttk.Entry(top, textvariable=self.var_extra).grid(row=2, column=2, columnspan=4, padx=6, pady=6, sticky="ew")

        btns = ttk.Frame(top)
        btns.grid(row=3, column=0, columnspan=12, sticky="w", padx=6, pady=(0, 6))
        self.btn_setup = ttk.Button(btns, text="Send setup", command=self._send_setup_only, state="disabled")
        self.btn_ca = ttk.Button(btns, text="Kalibrer (CA) nå", command=self._manual_ca, state="disabled")
        self.btn_run = ttk.Button(btns, text="Start run", command=self._start_run, state="disabled")
        self.btn_stop = ttk.Button(btns, text="Stopp", command=self._stop_run, state="disabled")
        self.btn_save = ttk.Button(btns, text="Lagre run-CSV…", command=self._save_run_csv, state="disabled")
        self.btn_setup.grid(row=0, column=0, padx=6)
        self.btn_ca.grid(row=0, column=1, padx=6)
        self.btn_run.grid(row=0, column=2, padx=6)
        self.btn_stop.grid(row=0, column=3, padx=6)
        self.btn_save.grid(row=0, column=4, padx=6)

        self.pbar = ttk.Progressbar(top, mode="determinate")
        self.pbar.grid(row=4, column=0, columnspan=12, sticky="ew", padx=6, pady=(6, 0))

        mid = ttk.LabelFrame(f, text="Resultater")
        mid.grid(row=2, column=0, columnspan=12, sticky="nsew", padx=10, pady=(0, 10))
        mid.columnconfigure(0, weight=1)
        mid.rowconfigure(0, weight=1)

        self.tree = ttk.Treeview(mid, columns=("freq", "gain", "nf", "ug", "un"), show="headings")
        self.tree.heading("freq", text="Freq (MHz)")
        self.tree.heading("gain", text="Gain (dB)")
        self.tree.heading("nf", text="NF (dB)")
        self.tree.heading("ug", text="±Gain")
        self.tree.heading("un", text="±NF")
        self.tree.grid(row=0, column=0, sticky="nsew")
        ysb = ttk.Scrollbar(mid, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=ysb.set)
        ysb.grid(row=0, column=1, sticky="ns")

        self.txt_raw = tk.Text(mid, height=6, wrap="none")
        self.txt_raw.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        self.tree.bind("<<TreeviewSelect>>", self._on_select_row)

    def _build_tab_plot(self):
        self.tab_plot.columnconfigure(0, weight=1)
        self.tab_plot.rowconfigure(1, weight=1)

        top = ttk.Frame(self.tab_plot)
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=10)

        self.var_metric = tk.StringVar(value="both")
        ttk.Label(top, text="Plot:").grid(row=0, column=0, padx=6)
        ttk.Combobox(top, textvariable=self.var_metric, values=["both", "nf", "gain"], width=10, state="readonly").grid(row=0, column=1, padx=6)
        ttk.Button(top, text="Oppdater", command=self.redraw_plot).grid(row=0, column=2, padx=6)
        ttk.Button(top, text="Lagre PNG…", command=self.save_plot_png).grid(row=0, column=3, padx=6)
        ttk.Button(top, text="Last run-CSV…", command=self.load_overlay).grid(row=0, column=4, padx=6)

        main = ttk.Frame(self.tab_plot)
        main.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0, 10))
        main.columnconfigure(0, weight=1)
        main.columnconfigure(1, weight=0)
        main.rowconfigure(0, weight=1)

        self.fig = Figure(figsize=(8.5, 5.6), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=main)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")

        side = ttk.LabelFrame(main, text="Overlays")
        side.grid(row=0, column=1, sticky="ns", padx=(10, 0))
        self.lst_overlay = tk.Listbox(side, height=18, width=32)
        self.lst_overlay.pack()
        ttk.Button(side, text="Fjern valgt", command=self.remove_overlay).pack(pady=6)
        ttk.Button(side, text="Tøm", command=self.clear_overlays).pack(pady=6)

        stats = ttk.LabelFrame(self.tab_plot, text="Statistikk")
        stats.grid(row=2, column=0, sticky="ew", padx=10, pady=(0, 10))
        self.txt_stats = tk.Text(stats, height=5, wrap="none")
        self.txt_stats.grid(row=0, column=0, sticky="ew")

    def _build_tab_acc(self):
        f = self.tab_acc
        for i in range(6):
            f.columnconfigure(i, weight=1)

        lf = ttk.LabelFrame(f, text="Accuracy")
        lf.grid(row=0, column=0, columnspan=6, sticky="ew", padx=10, pady=10)

        a = self.cfg.accuracy
        self.var_acc_enr = tk.DoubleVar(value=a.enr_unc_db)
        self.var_acc_mm = tk.DoubleVar(value=a.mismatch_unc_db)
        self.var_acc_nf = tk.DoubleVar(value=a.inst_nf_unc_db)
        self.var_acc_g = tk.DoubleVar(value=a.inst_gain_unc_db)
        self.var_acc_nf2_on = tk.BooleanVar(value=a.include_nf2_effect)
        self.var_acc_nf2 = tk.DoubleVar(value=a.nf2_db)
        self.var_acc_nf2s = tk.DoubleVar(value=a.nf2_scale_db_at_0)
        self.var_acc_k = tk.DoubleVar(value=a.k_sigma)

        labels = [
            ("ENR unc (dB):", self.var_acc_enr, 0, 0),
            ("Mismatch unc (dB):", self.var_acc_mm, 0, 2),
            ("Inst NF unc (dB):", self.var_acc_nf, 0, 4),
            ("Inst Gain unc (dB):", self.var_acc_g, 1, 0),
            ("NF2 (dB):", self.var_acc_nf2, 1, 2),
            ("NF2 scale@0 (dB):", self.var_acc_nf2s, 1, 4),
            ("k-sigma:", self.var_acc_k, 2, 0),
        ]
        for text, var, r, c in labels:
            ttk.Label(lf, text=text).grid(row=r, column=c, sticky="e", padx=6, pady=4)
            ttk.Entry(lf, textvariable=var, width=10).grid(row=r, column=c + 1, sticky="w", padx=6, pady=4)
        ttk.Checkbutton(lf, text="NF2-term deaktivert i denne versjonen", variable=self.var_acc_nf2_on, state="disabled").grid(row=2, column=2, columnspan=2, sticky="w", padx=6, pady=4)

        tf = ttk.LabelFrame(f, text="Tcold")
        tf.grid(row=1, column=0, columnspan=6, sticky="ew", padx=10, pady=(0, 10))

        hp = self.cfg.hp
        self.var_tcold = tk.DoubleVar(value=hp.tcold_k)
        self.var_tcold_setup = tk.BooleanVar(value=hp.send_tcold_in_setup)
        self.var_tcold_tpl = tk.StringVar(value=hp.tcold_cmd_template)

        ttk.Label(tf, text="Tcold (K):").grid(row=0, column=0, sticky="e", padx=6, pady=6)
        ttk.Entry(tf, textvariable=self.var_tcold, width=10).grid(row=0, column=1, sticky="w", padx=6, pady=6)
        ttk.Label(tf, text="Cmd template:").grid(row=0, column=2, sticky="e", padx=6, pady=6)
        ttk.Entry(tf, textvariable=self.var_tcold_tpl, width=24).grid(row=0, column=3, sticky="w", padx=6, pady=6)
        ttk.Checkbutton(tf, text="Send Tcold i setup", variable=self.var_tcold_setup).grid(row=0, column=4, sticky="w", padx=6, pady=6)
        ttk.Button(tf, text="Send Tcold nå", command=self._send_tcold_now).grid(row=1, column=0, padx=6, pady=6, sticky="w")

    def _build_tab_enr(self):
        f = self.tab_enr
        f.columnconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)

        top = ttk.Frame(f)
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=10)

        self.var_active_enr = tk.StringVar(value=self.active_enr_profile().name)
        self.cmb_enr = ttk.Combobox(top, textvariable=self.var_active_enr, values=self.enr_profile_names(), state="readonly")
        self.cmb_enr.grid(row=0, column=0, padx=6)
        self.cmb_enr.bind("<<ComboboxSelected>>", self._select_enr_profile)

        ttk.Button(top, text="Ny profil", command=self._new_enr_profile).grid(row=0, column=1, padx=6)
        ttk.Button(top, text="Last .enr…", command=self._load_enr).grid(row=0, column=2, padx=6)
        ttk.Button(top, text="Lagre .enr…", command=self._save_enr).grid(row=0, column=3, padx=6)
        ttk.Button(top, text="Send ENR nå", command=self._send_enr_now).grid(row=0, column=4, padx=6)

        self.tree_enr = ttk.Treeview(f, columns=("f", "enr"), show="headings")
        self.tree_enr.heading("f", text="Frequency (MHz)")
        self.tree_enr.heading("enr", text="ENR (dB)")
        self.tree_enr.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0, 10))

        bottom = ttk.LabelFrame(f, text="Programmering")
        bottom.grid(row=2, column=0, sticky="ew", padx=10, pady=(0, 10))

        p = self.active_enr_profile()
        self.var_enr_send_setup = tk.BooleanVar(value=p.send_in_setup)
        self.var_enr_tpl = tk.StringVar(value=p.send_template)

        ttk.Checkbutton(bottom, text="Send ENR i setup", variable=self.var_enr_send_setup).grid(row=0, column=0, sticky="w", padx=6, pady=6)
        ttk.Label(bottom, text="Template:").grid(row=0, column=1, sticky="e", padx=6, pady=6)
        ttk.Entry(bottom, textvariable=self.var_enr_tpl, width=28).grid(row=0, column=2, sticky="w", padx=6, pady=6)
        ttk.Button(bottom, text="Lagre profil", command=self._store_enr_profile_settings).grid(row=0, column=3, padx=6, pady=6)

        self._refresh_enr_tree()

    def _build_tab_cfg(self):
        f = self.tab_cfg
        f.columnconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)

        top = ttk.Frame(f)
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=10)
        ttk.Button(top, text="Lagre config…", command=self._save_config).grid(row=0, column=0, padx=6)
        ttk.Button(top, text="Last config…", command=self._load_config).grid(row=0, column=1, padx=6)

        self.txt_cfg = tk.Text(f, wrap="none")
        self.txt_cfg.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0, 10))
        self.refresh_cfg()

    # ---------- actions ----------
    def _connect(self):
        self.apply_ui_to_cfg()
        port = self.cfg.prologix.port
        if not port:
            messagebox.showerror("Feil", "Velg COM-port")
            return
        try:
            self.meter = HP8970Prologix(
                com_port=port,
                gpib_addr=self.cfg.dev_8970.gpib_addr,
                baudrate=self.cfg.prologix.baudrate,
                serial_timeout_s=self.cfg.prologix.serial_timeout_s,
                prologix_read_tmo_ms=self.cfg.prologix.prologix_read_tmo_ms,
                debug=self.cfg.prologix.debug,
            )
            self.btn_connect.configure(state="disabled")
            self.btn_disconnect.configure(state="normal")
            self.btn_setup.configure(state="normal")
            self.btn_ca.configure(state="normal")
            self.btn_run.configure(state="normal")
            self.lbl_conn.configure(text="Tilkoblet")
            self.log("INFO", f"Tilkoblet {port}")
            self.refresh_cfg()
        except Exception as exc:
            messagebox.showerror("Tilkoblingsfeil", str(exc))

    def _disconnect(self):
        try:
            self._stop_run()
            if self.meter:
                self.meter.close()
        finally:
            self.btn_connect.configure(state="normal")
            self.btn_disconnect.configure(state="disabled")
            self.btn_setup.configure(state="disabled")
            self.btn_ca.configure(state="disabled")
            self.btn_run.configure(state="disabled")
            self.lbl_conn.configure(text="Ikke tilkoblet")
            self.meter = None

    def _send_setup_only(self):
        if not self.meter:
            return
        self.apply_ui_to_cfg()
        prof = self.active_enr_profile()

        def worker():
            try:
                self.log("INFO", "Sending setup one by one...")
                self.meter.initialize_one_by_one(self.cfg.hp, prof)
                self.uiq.put(("info", "Setup sent."))
            except Exception as exc:
                self.uiq.put(("err", f"Setup error: {exc}"))

        threading.Thread(target=worker, daemon=True).start()

    def _manual_ca(self):
        if not self.meter:
            return
        self.apply_ui_to_cfg()

        def worker():
            try:
                self.log("INFO", "Manual CA started...")
                self.meter.manual_ca(self.cfg.hp.ca_wait_s)
                self.uiq.put(("info", "Manual CA done."))
            except Exception as exc:
                self.uiq.put(("err", f"CA error: {exc}"))

        threading.Thread(target=worker, daemon=True).start()

    def _send_tcold_now(self):
        if not self.meter:
            return
        self.apply_ui_to_cfg()

        def worker():
            try:
                cmd = self.cfg.hp.tcold_cmd_template.format(K=self.cfg.hp.tcold_k)
                self.meter.write_instrument(cmd)
                self.uiq.put(("info", f"Tcold sent: {cmd}"))
            except Exception as exc:
                self.uiq.put(("err", f"Tcold error: {exc}"))

        threading.Thread(target=worker, daemon=True).start()

    def _start_run(self):
        if not self.meter:
            return
        self.apply_ui_to_cfg()
        self.stop_event.clear()
        self.results.clear()

        for item in self.tree.get_children():
            self.tree.delete(item)
        self._raw_map.clear()
        self.txt_raw.delete("1.0", "end")
        self.btn_save.configure(state="disabled")

        try:
            points = build_frequency_points(self.cfg.hp.start_mhz, self.cfg.hp.stop_mhz, self.cfg.hp.step_mhz)
        except Exception as exc:
            messagebox.showerror("Sweep-feil", str(exc))
            return

        self.pbar.configure(maximum=max(1, len(points)), value=0)
        self.btn_run.configure(state="disabled")
        self.btn_stop.configure(state="normal")

        prof = self.active_enr_profile()

        def worker():
            try:
                self.log("INFO", "Initializing meter...")
                self.meter.initialize_one_by_one(self.cfg.hp, prof)

                if self.cfg.hp.auto_calibrate_in_run:
                    self.log("INFO", f"Auto CA enabled. Waiting {self.cfg.hp.ca_wait_s:.1f}s")
                    self.meter.manual_ca(self.cfg.hp.ca_wait_s)

                self.log("INFO", f"Planned points ({len(points)}): {', '.join(fmt_mhz_code(p) for p in points)} MHz")

                if self.cfg.hp.dummy_first_read and points:
                    self.meter.set_freq_mhz(points[0])
                    time.sleep(self.cfg.hp.settle_after_freq_s)
                    raw0, *_ = self.meter.get_data(self.cfg.hp.read_retries, self.cfg.hp.retry_pause_s)
                    self.uiq.put(("rx", raw0 if raw0 else "(tomt)"))
                    self.uiq.put(("info", "Dummy read on first point completed."))

                for i, freq_mhz in enumerate(points, start=1):
                    if self.stop_event.is_set():
                        break
                    self.meter.set_freq_mhz(freq_mhz)
                    time.sleep(self.cfg.hp.settle_after_freq_s)

                    raw, freq_hz, gain_db, nf_db = self.meter.get_data(self.cfg.hp.read_retries, self.cfg.hp.retry_pause_s)
                    self.uiq.put(("rx", raw if raw else "(tomt)"))
                    if freq_hz is None:
                        freq_hz = freq_mhz * 1e6

                    ug, un = self.cfg.accuracy.estimate_point_unc(gain_db, nf_db)
                    pt = MeasurementPoint(
                        freq_hz=float(freq_hz),
                        gain_db=gain_db,
                        nf_db=nf_db,
                        raw=raw,
                        tcold_k=self.cfg.hp.tcold_k,
                        unc_gain_db=ug,
                        unc_nf_db=un,
                    )
                    self.results.append(pt)

                    self.uiq.put(("point", json.dumps({
                        "i": i,
                        "n": len(points),
                        "freq_hz": pt.freq_hz,
                        "gain_db": pt.gain_db,
                        "nf_db": pt.nf_db,
                        "unc_gain_db": pt.unc_gain_db,
                        "unc_nf_db": pt.unc_nf_db,
                        "raw": pt.raw,
                    })))

                self.uiq.put(("done", ""))
            except Exception as exc:
                self.uiq.put(("err", f"Run error: {exc}"))
                self.uiq.put(("done", ""))

        threading.Thread(target=worker, daemon=True).start()

    def _stop_run(self):
        self.stop_event.set()
        self.btn_stop.configure(state="disabled")
        if self.meter:
            self.btn_run.configure(state="normal")

    def _save_run_csv(self):
        if not self.results:
            return
        fn = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv"), ("All", "*.*")])
        if not fn:
            return
        save_run_csv(Path(fn), self.results)
        self.log("INFO", f"Saved run CSV: {fn}")

    def _save_config(self):
        self.apply_ui_to_cfg()
        fn = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json"), ("All", "*.*")])
        if not fn:
            return
        Path(fn).write_text(self.cfg.to_json(), encoding="utf-8")
        self.refresh_cfg()
        self.log("INFO", f"Saved config: {fn}")

    def _load_config(self):
        fn = filedialog.askopenfilename(filetypes=[("JSON", "*.json"), ("All", "*.*")])
        if not fn:
            return
        self.cfg = AppConfig.from_dict(json.loads(Path(fn).read_text(encoding="utf-8")))

        self.var_port.set(self.cfg.prologix.port)
        self.var_baud.set(self.cfg.prologix.baudrate)
        self.var_addr.set(self.cfg.dev_8970.gpib_addr)

        hp = self.cfg.hp
        self.var_avg.set(hp.average_code)
        self.var_start.set(hp.start_mhz)
        self.var_stop.set(hp.stop_mhz)
        self.var_step.set(hp.step_mhz)
        self.var_auto_ca.set(hp.auto_calibrate_in_run)
        self.var_ca_wait.set(hp.ca_wait_s)
        self.var_settle_freq.set(hp.settle_after_freq_s)
        self.var_retries.set(hp.read_retries)
        self.var_retry_pause.set(hp.retry_pause_s)
        self.var_dummy.set(hp.dummy_first_read)
        self.var_use_8971.set(hp.use_8971c)
        self.var_extra.set(hp.microwave_extra_codes)

        acc = self.cfg.accuracy
        self.var_acc_enr.set(acc.enr_unc_db)
        self.var_acc_mm.set(acc.mismatch_unc_db)
        self.var_acc_nf.set(acc.inst_nf_unc_db)
        self.var_acc_g.set(acc.inst_gain_unc_db)
        self.var_acc_nf2_on.set(acc.include_nf2_effect)
        self.var_acc_nf2.set(acc.nf2_db)
        self.var_acc_nf2s.set(acc.nf2_scale_db_at_0)
        self.var_acc_k.set(acc.k_sigma)

        self.var_tcold.set(hp.tcold_k)
        self.var_tcold_setup.set(hp.send_tcold_in_setup)
        self.var_tcold_tpl.set(hp.tcold_cmd_template)

        self.var_active_enr.set(self.active_enr_profile().name)
        self.var_enr_send_setup.set(self.active_enr_profile().send_in_setup)
        self.var_enr_tpl.set(self.active_enr_profile().send_template)
        self._refresh_enr_tree()

        self.refresh_cfg()
        self.log("INFO", f"Loaded config: {fn}")

    # ---------- ENR ----------
    def _select_enr_profile(self, _evt=None):
        name = self.var_active_enr.get().strip()
        for i, p in enumerate(self.cfg.enr_profiles):
            if p.name == name:
                self.cfg.active_enr_profile = i
                break
        p = self.active_enr_profile()
        self.var_enr_send_setup.set(p.send_in_setup)
        self.var_enr_tpl.set(p.send_template)
        self._refresh_enr_tree()
        self.refresh_cfg()

    def _new_enr_profile(self):
        name = f"ENR {len(self.cfg.enr_profiles) + 1}"
        self.cfg.enr_profiles.append(ENRProfile(name=name))
        self.cfg.active_enr_profile = len(self.cfg.enr_profiles) - 1
        self.cmb_enr["values"] = self.enr_profile_names()
        self.var_active_enr.set(self.active_enr_profile().name)
        self.var_enr_send_setup.set(self.active_enr_profile().send_in_setup)
        self.var_enr_tpl.set(self.active_enr_profile().send_template)
        self._refresh_enr_tree()
        self.refresh_cfg()

    def _store_enr_profile_settings(self):
        p = self.active_enr_profile()
        p.send_in_setup = bool(self.var_enr_send_setup.get())
        p.send_template = self.var_enr_tpl.get().strip() or p.send_template
        self.refresh_cfg()
        self.log("INFO", f"Stored ENR profile settings: {p.name}")

    def _load_enr(self):
        fn = filedialog.askopenfilename(filetypes=[("ENR", "*.enr"), ("CSV", "*.csv"), ("All", "*.*")])
        if not fn:
            return
        p = self.active_enr_profile()
        p.points = load_enr_file(Path(fn))
        p.file_path = fn
        self._refresh_enr_tree()
        self.refresh_cfg()
        self.log("INFO", f"Loaded ENR: {Path(fn).name}")

    def _save_enr(self):
        fn = filedialog.asksaveasfilename(defaultextension=".enr", filetypes=[("ENR", "*.enr"), ("All", "*.*")])
        if not fn:
            return
        p = self.active_enr_profile()
        save_enr_file(Path(fn), p.points)
        p.file_path = fn
        self.refresh_cfg()
        self.log("INFO", f"Saved ENR: {Path(fn).name}")

    def _send_enr_now(self):
        if not self.meter:
            return
        self._store_enr_profile_settings()
        p = self.active_enr_profile()

        def worker():
            try:
                if not p.points:
                    raise ValueError("Aktiv ENR-profil er tom")
                for pt in sorted(p.points, key=lambda x: x.freq_mhz):
                    cmd = p.send_template.format(F=pt.freq_mhz, F_mhz=pt.freq_mhz, ENR=pt.enr_db)
                    self.meter.write_instrument(cmd, sleep_s=0.02)
                    self.uiq.put(("tx", f"[ENR] {cmd}"))
                self.uiq.put(("info", "ENR table sent."))
            except Exception as exc:
                self.uiq.put(("err", f"ENR send error: {exc}"))

        threading.Thread(target=worker, daemon=True).start()

    def _refresh_enr_tree(self):
        for it in self.tree_enr.get_children():
            self.tree_enr.delete(it)
        for pt in sorted(self.active_enr_profile().points, key=lambda x: x.freq_mhz):
            self.tree_enr.insert("", "end", values=(f"{pt.freq_mhz:.6g}", f"{pt.enr_db:.6g}"))

    # ---------- plot ----------
    def _stats_text(self, ds: OverlayDataset) -> str:
        nf_vals = [float(v) for v in ds.nfs if v is not None]
        g_vals = [float(v) for v in ds.gains if v is not None]
        mnf, snf = mean_std(nf_vals)
        mg, sg = mean_std(g_vals)
        parts = [f"{ds.label}:"]
        if mnf is not None:
            parts.append(f"  NF mean={mnf:.3f} dB, std={snf:.3f} dB")
        if mg is not None:
            parts.append(f"  Gain mean={mg:.3f} dB, std={sg:.3f} dB")
        return "\n".join(parts)

    def redraw_plot(self):
        metric = self.var_metric.get().strip().lower()
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        ax.grid(True, alpha=0.35)
        ax.set_xlabel("Frequency (MHz)")

        current = OverlayDataset(
            "Current run",
            [pt.freq_hz for pt in self.results],
            [pt.gain_db for pt in self.results],
            [pt.nf_db for pt in self.results],
            [pt.tcold_k for pt in self.results],
            [pt.unc_gain_db for pt in self.results],
            [pt.unc_nf_db for pt in self.results],
        )
        datasets = [current] + self.overlays

        self.txt_stats.delete("1.0", "end")
        self.txt_stats.insert("end", "\n".join(self._stats_text(ds) for ds in datasets))

        palette = default_palette()

        def plot_band(ax_obj, xs_hz, ys, unc, line_color: str, label_line: str, label_band: str | None):
            xx, yy, lo, hi = [], [], [], []
            for x, y, u in zip(xs_hz, ys, unc):
                if y is None:
                    continue
                xv = x / 1e6
                yv = float(y)
                uv = 0.0 if u is None else float(u)
                xx.append(xv)
                yy.append(yv)
                lo.append(yv - uv)
                hi.append(yv + uv)
            if not xx:
                return
            ax_obj.plot(xx, yy, linestyle="-", marker="o", linewidth=1.8, markersize=4, color=line_color, label=label_line)
            if any((u is not None and float(u) > 0) for u in unc):
                ax_obj.fill_between(xx, lo, hi, color=line_color, alpha=0.15, linewidth=0, label=label_band)

        if metric == "nf":
            ax.set_ylabel("Noise Figure (dB)")
            for idx, ds in enumerate(datasets):
                base = palette[idx % len(palette)]
                nf_color = darken_hex(base, 0.18)
                plot_band(ax, ds.xs_hz, ds.nfs, ds.unc_nf, nf_color, f"{ds.label} NF", f"{ds.label} NF uncertainty")
            ax.legend(loc="best", fontsize=8)

        elif metric == "gain":
            ax.set_ylabel("Gain (dB)")
            for idx, ds in enumerate(datasets):
                base = palette[idx % len(palette)]
                g_color = lighten_hex(base, 0.22)
                plot_band(ax, ds.xs_hz, ds.gains, ds.unc_gain, g_color, f"{ds.label} Gain", f"{ds.label} Gain uncertainty")
            ax.legend(loc="best", fontsize=8)

        else:
            ax.set_ylabel("Noise Figure (dB)")
            ax2 = ax.twinx()
            ax2.set_ylabel("Gain (dB)")

            for idx, ds in enumerate(datasets):
                base = palette[idx % len(palette)]
                nf_color = darken_hex(base, 0.18)
                g_color = lighten_hex(base, 0.22)
                plot_band(ax, ds.xs_hz, ds.nfs, ds.unc_nf, nf_color, f"{ds.label} NF", f"{ds.label} NF uncertainty")
                plot_band(ax2, ds.xs_hz, ds.gains, ds.unc_gain, g_color, f"{ds.label} Gain", f"{ds.label} Gain uncertainty")

            h1, l1 = ax.get_legend_handles_labels()
            h2, l2 = ax2.get_legend_handles_labels()
            if h1 or h2:
                ax.legend(h1 + h2, l1 + l2, loc="best", fontsize=8)

        self.fig.tight_layout()
        self.canvas.draw()

    def save_plot_png(self):
        fn = filedialog.asksaveasfilename(defaultextension=".png", filetypes=[("PNG", "*.png"), ("All", "*.*")])
        if not fn:
            return
        self.fig.savefig(fn, dpi=150)
        self.log("INFO", f"Plot saved: {fn}")

    def load_overlay(self):
        fns = filedialog.askopenfilenames(filetypes=[("CSV", "*.csv"), ("All", "*.*")])
        if not fns:
            return
        for fn in fns:
            ds = load_run_csv(Path(fn))
            ds.label = Path(fn).name
            self.overlays.append(ds)
            self.log("INFO", f"Overlay loaded: {ds.label}")
        self.refresh_overlay_list()
        self.redraw_plot()

    def refresh_overlay_list(self):
        self.lst_overlay.delete(0, "end")
        for ds in self.overlays:
            self.lst_overlay.insert("end", ds.label)

    def remove_overlay(self):
        sel = self.lst_overlay.curselection()
        if not sel:
            return
        idx = sel[0]
        if 0 <= idx < len(self.overlays):
            removed = self.overlays.pop(idx)
            self.log("INFO", f"Overlay removed: {removed.label}")
        self.refresh_overlay_list()
        self.redraw_plot()

    def clear_overlays(self):
        self.overlays.clear()
        self.refresh_overlay_list()
        self.redraw_plot()

    # ---------- misc ----------
    def _on_select_row(self, _evt=None):
        sel = self.tree.selection()
        if not sel:
            return
        self.txt_raw.delete("1.0", "end")
        self.txt_raw.insert("end", self._raw_map.get(sel[0], ""))

    def _drain_queue(self):
        try:
            while True:
                kind, payload = self.uiq.get_nowait()
                if kind == "info":
                    self.log("INFO", payload)
                elif kind == "err":
                    self.log("ERR", payload)
                elif kind == "rx":
                    self.log("RX", payload)
                elif kind == "tx":
                    self.log("TX", payload)
                elif kind == "point":
                    d = json.loads(payload)
                    i, n = int(d["i"]), int(d["n"])
                    self.pbar.configure(value=i)
                    freq = d.get("freq_hz")
                    gain = d.get("gain_db")
                    nf = d.get("nf_db")
                    ug = d.get("unc_gain_db")
                    un = d.get("unc_nf_db")
                    raw = d.get("raw", "")
                    item = self.tree.insert("", "end", values=(
                        "" if freq is None else f"{float(freq)/1e6:.6g}",
                        "" if gain is None else f"{float(gain):.6g}",
                        "" if nf is None else f"{float(nf):.6g}",
                        "" if ug is None else f"{float(ug):.6g}",
                        "" if un is None else f"{float(un):.6g}",
                    ))
                    self._raw_map[item] = raw
                    if i >= n:
                        self.btn_save.configure(state="normal")
                elif kind == "done":
                    self.btn_stop.configure(state="disabled")
                    if self.meter:
                        self.btn_run.configure(state="normal")
                    self.btn_save.configure(state="normal" if self.results else "disabled")
                    self.redraw_plot()
        except queue.Empty:
            pass
        self.after(60, self._drain_queue)

    def _on_close(self):
        try:
            self._stop_run()
            if self.meter:
                self.meter.close()
        finally:
            self.destroy()


def main():
    App().mainloop()


if __name__ == "__main__":
    main()
