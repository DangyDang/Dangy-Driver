"""DangyDriver - Motor Control Console (GUI for the DangyDrv driver)."""
from __future__ import annotations

import csv
import time
import traceback
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from typing import Callable, Optional

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QFont, QIcon, QPixmap, QPainter
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QButtonGroup, QComboBox, QDoubleSpinBox, QFileDialog, QFrame,
    QGridLayout, QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit,
    QProgressBar, QPushButton, QSizePolicy, QSpinBox, QStackedWidget, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QWidget,
)

from . import protocol as P
from . import theme as T
from .autotune import AutoTuner, Gains, Model, TuneCallbacks, VerifyResult
from .device import Device
from .transport import CanTransport, SerialTransport, TcpTransport, list_serial_ports, parse_tcp
from .widgets import Card, Dot, Gauge, Logo, StatCard

APP_NAME = "DangyDriver"
APP_VERSION = "1.0.0"

PARAM_HELP = {
    "CPR": "counts per output rev (11 PPR × 4 × 131 = 5764)",
    "ENC_INV": "invert encoder direction", "MOT_INV": "invert motor direction",
    "SHUNT": "shunt resistance R20/R21 (Ω) – PLACEHOLDER", "AMP_GAIN": "op-amp gain (1 + R12/R11)",
    "I_SCALE": "current calibration factor – PLACEHOLDER", "DUTY_MAX": "maximum duty (IR2104 bootstrap)",
    "I_LIMIT": "current limit (A)", "OC_PEAK": "instantaneous overcurrent threshold (A)",
    "I_CONT": "allowed continuous current (A)", "I2T_MAX": "I²t threshold (A²s)",
    "STALL_DUTY": "minimum duty for stall detection", "STALL_MS": "stall time before fault (ms)",
    "CMD_TIMEOUT": "command timeout in RUN (ms, 0 = off)",
    "CUR_KP": "current PI – Kp", "CUR_KI": "current PI – Ki",
    "VEL_KP": "velocity PI – Kp", "VEL_KI": "velocity PI – Ki", "VEL_LPF": "velocity filter (Hz)",
    "POS_KP": "position PID – Kp", "POS_KI": "position PID – Ki", "POS_KD": "position PID – Kd",
    "POS_IMAX": "integral limit (duty)", "POS_TOL": "in-position threshold (counts)",
    "FRICTION": "friction compensation (duty)", "PROF_VMAX": "profile: maximum velocity (°/s, 0 = off)",
    "PROF_AMAX": "profile: maximum acceleration (°/s²)", "CAL_DUTY_MAX": "maximum duty during auto-PID",
    "TUNED": "1 = PID gains from auto-tune present", "MODEL_K": "model: K (°/s/duty)", "MODEL_TAU": "model: τ (s)",
    "UART_BAUD": "UART baud (after REBOOT)", "CAN_BAUD": "CAN bit/s (after REBOOT)", "CAN_NODE": "CAN node (after REBOOT)",
}


# ======================================================================
class Bridge(QObject):
    """Forwards events from background threads to the UI thread."""
    telemetry = Signal(object)
    text_line = Signal(str)
    disconnected = Signal(str)
    cmd_done = Signal(object, object)       # callback, result
    cmd_error = Signal(str)
    tune_log = Signal(str)
    tune_stage = Signal(str, int)
    tune_sysid = Signal(object)
    tune_model = Signal(object)
    tune_gains = Signal(object, int)
    tune_verify = Signal(object, int)
    tune_trace = Signal(object)
    tune_finished = Signal(bool, str)


def styled_plot(title: str, unit: str, color: str) -> pg.PlotWidget:
    w = pg.PlotWidget()
    w.setBackground(T.CARD)
    w.showGrid(x=True, y=True, alpha=0.15)
    for ax in ("left", "bottom"):
        a = w.getAxis(ax)
        a.setPen(pg.mkPen(T.BORDER))
        a.setTextPen(pg.mkPen(T.MUTED))
    w.setLabel("left", f"{title} ({unit})", color=color)
    w.setMenuEnabled(False)
    w.setMouseEnabled(x=False, y=True)
    w.setMinimumHeight(90)
    # values extremely close to 0 (e.g. 1e-34) lock autorange at a tiny scale
    w.getViewBox().setLimits(minYRange=0.01)
    return w


def section_label(text: str) -> QLabel:
    l = QLabel(text)
    l.setObjectName("muted")
    return l


# ======================================================================
class MainWindow(QMainWindow):
    WINDOWS = {"1s": 1.0, "10s": 10.0, "60s": 60.0}

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(f"{APP_NAME} – Motor Control Console")
        self.resize(1360, 820)
        self.setWindowIcon(self._make_icon())

        self.dev = Device()
        self.bridge = Bridge()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.tuner: Optional[AutoTuner] = None
        self.last_t: Optional[P.Telemetry] = None
        self.window_s = 10.0
        self.buf = deque(maxlen=60 * 200)           # (t, pos, ref, rpm, A, duty)
        self.t_offset: Optional[float] = None
        self.recording: Optional[csv.writer] = None
        self.rec_file = None
        self.last_rx = 0.0

        self.dev.on_telemetry = self.bridge.telemetry.emit
        self.dev.on_text_line = self.bridge.text_line.emit
        self.dev.on_disconnected = self.bridge.disconnected.emit
        self.bridge.telemetry.connect(self._on_telemetry)
        self.bridge.text_line.connect(self._on_text_line)
        self.bridge.disconnected.connect(self._on_disconnected)
        self.bridge.cmd_done.connect(lambda cb, res: cb(res) if cb else None)
        self.bridge.cmd_error.connect(self._toast_error)

        self._build_ui()
        self._set_connected(False)

        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(self._refresh_plots)
        self.plot_timer.start(40)
        self.hb_timer = QTimer(self)
        self.hb_timer.timeout.connect(self._heartbeat)
        self.hb_timer.start(250)

    # ------------------------------------------------------------------ ui
    def _make_icon(self) -> QIcon:
        pm = QPixmap(64, 64)
        pm.fill(Qt.transparent)
        Logo(40).render(pm)
        return QIcon(pm)

    def _build_ui(self) -> None:
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._build_header())
        mid = QHBoxLayout()
        mid.setSpacing(0)
        mid.addWidget(self._build_sidebar())
        self.stack = QStackedWidget()
        mid.addWidget(self.stack, 1)
        v.addLayout(mid, 1)
        v.addWidget(self._build_statusbar())

        self.stack.addWidget(self._page_home())
        self.stack.addWidget(self._page_telemetry())
        self.stack.addWidget(self._page_autopid())
        self.stack.addWidget(self._page_settings())
        self.stack.addWidget(self._page_about())

    def _build_header(self) -> QWidget:
        h = QFrame()
        h.setObjectName("header")
        h.setFixedHeight(72)
        l = QHBoxLayout(h)
        l.setContentsMargins(24, 8, 24, 8)
        l.setSpacing(16)
        l.addWidget(Logo(40))
        sep = QFrame(); sep.setFixedSize(1, 34); sep.setStyleSheet(f"background:{T.BORDER};")
        l.addWidget(sep)
        b = QLabel(APP_NAME); b.setObjectName("brand")
        l.addWidget(b)
        sep2 = QFrame(); sep2.setFixedSize(1, 34); sep2.setStyleSheet(f"background:{T.BORDER};")
        l.addWidget(sep2)
        s = QLabel("Motor Control Console"); s.setObjectName("subtitle")
        l.addWidget(s)
        l.addStretch(1)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(240)
        self.port_combo.setEditable(True)
        self.port_combo.setToolTip("COM port (UART), or localhost:9090 for RTT over ST-Link (run 'make rtt' first). You can type a port.")
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "230400", "460800", "921600", "57600", "9600"])
        self.refresh_btn = QPushButton("↻")
        self.refresh_btn.setToolTip("Rescan COM ports")
        self.refresh_btn.setFixedWidth(40)
        self.refresh_btn.clicked.connect(self._refresh_ports)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.setMinimumWidth(110)
        self.connect_btn.clicked.connect(self._toggle_connect)
        for w_ in (self.port_combo, self.baud_combo, self.refresh_btn, self.connect_btn):
            l.addWidget(w_)
        sep3 = QFrame(); sep3.setFixedSize(1, 34); sep3.setStyleSheet(f"background:{T.BORDER};")
        l.addWidget(sep3)
        self.conn_dot = Dot(T.MUTED)
        self.conn_label = QLabel("Disconnected")
        self.conn_label.setStyleSheet(f"color:{T.MUTED}; font-size:15px;")
        self.fw_label = QLabel("")
        self.fw_label.setObjectName("muted")
        l.addWidget(self.conn_dot)
        l.addWidget(self.conn_label)
        l.addWidget(self.fw_label)
        self._refresh_ports()
        return h

    def _build_sidebar(self) -> QWidget:
        s = QFrame()
        s.setObjectName("sidebar")
        s.setFixedWidth(210)
        l = QVBoxLayout(s)
        l.setContentsMargins(10, 30, 10, 20)
        l.setSpacing(6)
        self.nav_group = QButtonGroup(self)
        items = [("⌂   Home", 0), ("∿   Telemetry", 1), ("◎   Auto-PID", 2), ("⚙   Settings", 3), ("ⓘ   About", 4)]
        for text, idx in items:
            b = QPushButton(text)
            b.setObjectName("nav")
            b.setCheckable(True)
            b.clicked.connect(lambda _=False, i=idx: self.stack.setCurrentIndex(i))
            self.nav_group.addButton(b, idx)
            l.addWidget(b)
        self.nav_group.button(0).setChecked(True)
        l.addStretch(1)
        lg = Logo(46, "#1d4f9c")
        l.addWidget(lg, 0, Qt.AlignHCenter)
        return s

    def _build_statusbar(self) -> QWidget:
        f = QFrame()
        f.setObjectName("statusbar")
        f.setFixedHeight(40)
        l = QHBoxLayout(f)
        l.setContentsMargins(24, 0, 24, 0)
        l.setSpacing(14)
        a = QLabel(f"▣  {APP_NAME} v{APP_VERSION}"); a.setObjectName("muted")
        l.addWidget(a)
        sep = QFrame(); sep.setFixedSize(1, 20); sep.setStyleSheet(f"background:{T.BORDER};")
        l.addWidget(sep)
        self.sb_dot = Dot(T.MUTED, 10)
        self.sb_link = QLabel("UART / CAN")
        self.sb_link.setObjectName("muted")
        l.addWidget(self.sb_dot)
        l.addWidget(self.sb_link)
        l.addStretch(1)
        self.sb_msg = QLabel("")
        self.sb_msg.setObjectName("muted")
        l.addWidget(self.sb_msg)
        self.sb_tuned = QLabel("")
        l.addWidget(self.sb_tuned)
        return f

    # ------------------------------------------------------------ Home
    def _page_home(self) -> QWidget:
        page = QWidget(); page.setObjectName("page")
        g = QGridLayout(page)
        g.setContentsMargins(28, 24, 28, 24)
        g.setHorizontalSpacing(24)
        g.setVerticalSpacing(20)

        # --- status ---
        st = Card()
        row = QHBoxLayout()
        colA = QVBoxLayout()
        top = QHBoxLayout()
        self.state_dot = Dot(T.MUTED, 18)
        lab = QLabel("Motor Status"); lab.setStyleSheet("font-size:17px;")
        top.addWidget(self.state_dot); top.addWidget(lab); top.addStretch(1)
        colA.addLayout(top)
        self.state_text = QLabel("Offline"); self.state_text.setObjectName("stateText")
        colA.addWidget(self.state_text)
        self.mode_text = QLabel(""); self.mode_text.setObjectName("muted")
        colA.addWidget(self.mode_text)
        row.addLayout(colA, 1)
        vs = QFrame(); vs.setFixedWidth(1); vs.setStyleSheet(f"background:{T.BORDER};")
        row.addWidget(vs)
        colB = QVBoxLayout()
        u = QLabel("Uptime"); u.setObjectName("muted"); u.setStyleSheet("font-size:16px;")
        self.uptime = QLabel("--:--:--"); self.uptime.setObjectName("uptime")
        colB.addStretch(1); colB.addWidget(u); colB.addWidget(self.uptime); colB.addStretch(1)
        row.addSpacing(16)
        row.addLayout(colB)
        st.lay.addLayout(row)

        self.fault_banner = QFrame(); self.fault_banner.setObjectName("faultBanner")
        fb = QHBoxLayout(self.fault_banner)
        fb.setContentsMargins(14, 8, 10, 8)
        self.fault_text = QLabel("")
        self.fault_text.setStyleSheet(f"color:#ff8a8e; font-weight:600;")
        self.fault_text.setWordWrap(True)
        clr = QPushButton("Clear fault"); clr.setObjectName("danger")
        clr.clicked.connect(lambda: self._cmd(self.dev.clear, desc="CLEAR"))
        fb.addWidget(self.fault_text, 1); fb.addWidget(clr)
        self.fault_banner.hide()
        st.lay.addWidget(self.fault_banner)
        g.addWidget(st, 0, 0, 1, 2)

        # --- gauge ---
        self.gauge = Gauge()
        gw = QWidget(); gl = QVBoxLayout(gw); gl.setContentsMargins(0, 0, 0, 0); gl.addWidget(self.gauge)
        g.addWidget(gw, 1, 0, 1, 2)

        self.vel_card = StatCard("Velocity", "⚡", "RPM", T.ACCENT2)
        self.cur_card = StatCard("Current", "Ⓐ", "A", T.ORANGE)
        g.addWidget(self.vel_card, 2, 0)
        g.addWidget(self.cur_card, 2, 1)

        # --- telemetry ---
        tc = Card("Telemetry", "∿")
        seg = QHBoxLayout(); seg.setSpacing(2)
        segw = QFrame(); segw.setStyleSheet(f"background:{T.BG2}; border-radius:16px;")
        segw.setLayout(seg); seg.setContentsMargins(4, 3, 4, 3)
        self.win_group = QButtonGroup(self)
        for i, k in enumerate(("1s", "10s", "60s")):
            b = QPushButton(k); b.setObjectName("seg"); b.setCheckable(True)
            b.clicked.connect(lambda _=False, kk=k: self._set_window(kk))
            self.win_group.addButton(b, i)
            seg.addWidget(b)
        self.win_group.button(1).setChecked(True)
        tc.header.addWidget(segw)
        self.home_plots = {}
        for key, title, unit, color in (("pos", "Position", "°", T.ACCENT2), ("rpm", "Velocity", "rpm", T.ORANGE),
                                        ("amp", "Current", "A", T.GREEN)):
            pw = styled_plot(title, unit, color)
            curve = pw.plot(pen=pg.mkPen(color, width=2))
            self.home_plots[key] = (pw, curve)
            tc.lay.addWidget(pw)
        for k in ("pos", "rpm"):
            self.home_plots[k][0].getAxis("bottom").setStyle(showValues=False)
        self.home_plots["amp"][0].setLabel("bottom", "t (s)", color=T.MUTED)
        self.home_plots["rpm"][0].setXLink(self.home_plots["pos"][0])
        self.home_plots["amp"][0].setXLink(self.home_plots["pos"][0])
        self.home_ref_curve = self.home_plots["pos"][0].plot(pen=pg.mkPen(T.MUTED, width=1, style=Qt.DashLine))
        g.addWidget(tc, 0, 2, 2, 1)

        # --- control ---
        cc = Card("Control", "⌖")
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(["OPEN – duty (%)", "CUR – current (A)", "VEL – velocity (rpm)", "POS – position (°)"])
        self.mode_combo.setCurrentIndex(3)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        cc.header.addWidget(QLabel("Mode"))
        cc.header.addWidget(self.mode_combo)
        btns = QHBoxLayout(); btns.setSpacing(14)
        self.start_btn = QPushButton("▶  Start"); self.start_btn.setObjectName("primary")
        self.pause_btn = QPushButton("❚❚  Pause")
        self.stop_btn = QPushButton("■  Stop"); self.stop_btn.setObjectName("danger")
        for b in (self.start_btn, self.pause_btn, self.stop_btn):
            b.setProperty("class", "big"); b.setMinimumHeight(52)
            b.setStyleSheet("font-size:17px;")
            btns.addWidget(b)
        self.start_btn.setToolTip("ENABLE: run with the selected mode + target")
        self.pause_btn.setToolTip("BRAKE: both low sides on")
        self.stop_btn.setToolTip("DISABLE: coast (H-bridge off)")
        self.start_btn.clicked.connect(self._start)
        self.pause_btn.clicked.connect(lambda: self._cmd(self.dev.brake, desc="BRAKE"))
        self.stop_btn.clicked.connect(lambda: self._cmd(self.dev.disable, desc="DISABLE"))
        cc.lay.addLayout(btns)

        tr = QHBoxLayout(); tr.setSpacing(14)
        self.target_label = QLabel("Target Position"); self.target_label.setStyleSheet("font-size:16px;")
        self.target_label.setObjectName("muted")
        self.target_spin = QDoubleSpinBox(); self.target_spin.setObjectName("targetSpin")
        self.target_spin.setDecimals(2); self.target_spin.setRange(-1e6, 1e6)
        self.target_spin.setValue(90.0); self.target_spin.setSuffix(" °"); self.target_spin.setMinimumWidth(170)
        self.target_spin.setKeyboardTracking(False)
        self.goto_btn = QPushButton("⌖  Go To"); self.goto_btn.setMinimumHeight(44)
        self.goto_btn.clicked.connect(self._goto)
        self.zero_btn = QPushButton("Zero"); self.zero_btn.setMinimumHeight(44)
        self.zero_btn.setToolTip("Set the current angle to 0")
        self.zero_btn.clicked.connect(lambda: self._cmd(self.dev.zero, desc="ZERO"))
        tr.addWidget(self.target_label); tr.addWidget(self.target_spin, 1); tr.addWidget(self.goto_btn); tr.addWidget(self.zero_btn)
        cc.lay.addLayout(tr)
        g.addWidget(cc, 2, 2)

        g.setColumnStretch(0, 1); g.setColumnStretch(1, 1); g.setColumnStretch(2, 2)
        g.setRowStretch(1, 1)
        self.control_widgets = [self.start_btn, self.pause_btn, self.stop_btn, self.goto_btn, self.zero_btn,
                                self.mode_combo, self.target_spin]
        return page

    # ------------------------------------------------------------ Telemetry page
    def _page_telemetry(self) -> QWidget:
        page = QWidget(); page.setObjectName("page")
        v = QVBoxLayout(page); v.setContentsMargins(28, 24, 28, 24); v.setSpacing(16)
        card = Card("Telemetry", "∿")
        card.header.addWidget(QLabel("Stream rate"))
        self.rate_combo = QComboBox(); self.rate_combo.addItems(["20", "50", "100", "200"])
        self.rate_combo.setCurrentText("50")
        self.rate_combo.currentTextChanged.connect(lambda s: self._cmd(lambda: self.dev.stream(int(s)), desc="STREAM"))
        card.header.addWidget(self.rate_combo)
        card.header.addWidget(QLabel("Hz   Window"))
        self.win_combo2 = QComboBox(); self.win_combo2.addItems(["1s", "10s", "60s"]); self.win_combo2.setCurrentText("10s")
        self.win_combo2.currentTextChanged.connect(self._set_window)
        card.header.addWidget(self.win_combo2)
        self.pause_plot_btn = QPushButton("Pause plots"); self.pause_plot_btn.setCheckable(True)
        card.header.addWidget(self.pause_plot_btn)
        self.rec_btn = QPushButton("● Record CSV"); self.rec_btn.setCheckable(True)
        self.rec_btn.toggled.connect(self._toggle_record)
        card.header.addWidget(self.rec_btn)
        self.tel_plots = {}
        for key, title, unit, color in (("pos", "Position", "°", T.ACCENT2), ("rpm", "Velocity", "rpm", T.ORANGE),
                                        ("amp", "Current", "A", T.GREEN), ("duty", "Duty", "%", T.PURPLE)):
            pw = styled_plot(title, unit, color)
            self.tel_plots[key] = (pw, pw.plot(pen=pg.mkPen(color, width=2)))
            card.lay.addWidget(pw, 1)
        for k in ("rpm", "amp", "duty"):
            self.tel_plots[k][0].setXLink(self.tel_plots["pos"][0])
        for k in ("pos", "rpm", "amp"):
            self.tel_plots[k][0].getAxis("bottom").setStyle(showValues=False)
        self.tel_plots["duty"][0].setLabel("bottom", "t (s)", color=T.MUTED)
        self.tel_ref_curve = self.tel_plots["pos"][0].plot(pen=pg.mkPen(T.MUTED, width=1, style=Qt.DashLine))
        v.addWidget(card, 1)
        return page

    # ------------------------------------------------------------ Auto-PID page
    def _page_autopid(self) -> QWidget:
        page = QWidget(); page.setObjectName("page")
        g = QGridLayout(page); g.setContentsMargins(28, 24, 28, 24); g.setSpacing(20)

        top = Card("Auto-PID", "◎")
        info = QLabel("Identifies the transfer function → computes PI/PID → verifies 45/90/135/180° "
                      "(error ≤ POS_TOL counts for 200 ms) → saves to flash, Calib LED on. "
                      "The shaft must turn freely.")
        info.setWordWrap(True); info.setObjectName("muted")
        top.lay.addWidget(info)
        r = QHBoxLayout()
        self.tune_btn = QPushButton("▶  Start Auto-PID"); self.tune_btn.setObjectName("primary")
        self.tune_btn.setMinimumHeight(44)
        self.tune_btn.clicked.connect(self._tune_start)
        self.tune_abort_btn = QPushButton("■  Cancel"); self.tune_abort_btn.setObjectName("danger")
        self.tune_abort_btn.setMinimumHeight(44); self.tune_abort_btn.setEnabled(False)
        self.tune_abort_btn.clicked.connect(self._tune_abort)
        r.addWidget(self.tune_btn); r.addWidget(self.tune_abort_btn)
        r.addSpacing(20)
        r.addWidget(QLabel("Attempts"))
        self.tune_attempts = QSpinBox(); self.tune_attempts.setRange(1, 10); self.tune_attempts.setValue(4)
        r.addWidget(self.tune_attempts)
        r.addSpacing(20)
        self.tune_stage = QLabel("Ready"); self.tune_stage.setStyleSheet("font-size:15px;")
        r.addWidget(self.tune_stage, 1)
        self.tune_prog = QProgressBar(); self.tune_prog.setRange(0, 100); self.tune_prog.setMinimumWidth(260)
        r.addWidget(self.tune_prog)
        top.lay.addLayout(r)
        g.addWidget(top, 0, 0, 1, 2)

        # plots
        pc = Card("Identification: step response", "∿")
        self.sysid_plot = styled_plot("Velocity", "rpm", T.ORANGE)
        self.sysid_plot.addLegend(offset=(-10, 5), labelTextColor=T.MUTED, brush=pg.mkBrush(T.CARD))
        self.sysid_meas = self.sysid_plot.plot(pen=pg.mkPen(T.ORANGE, width=2), name="measured")
        self.sysid_model = self.sysid_plot.plot(pen=pg.mkPen(T.ACCENT2, width=2, style=Qt.DashLine), name="model")
        self.sysid_duty = self.sysid_plot.plot(pen=pg.mkPen(T.PURPLE, width=1), name="duty × 50")
        pc.lay.addWidget(self.sysid_plot, 1)
        self.tf_label = QLabel("θ(s)/u(s) = —"); self.tf_label.setStyleSheet("font-size:17px; font-family:'Cambria Math','DejaVu Serif',serif;")
        pc.lay.addWidget(self.tf_label)
        self.model_label = QLabel(""); self.model_label.setObjectName("muted")
        pc.lay.addWidget(self.model_label)
        g.addWidget(pc, 1, 0)

        vc = Card("Verification: position response", "⌖")
        self.verify_plot = styled_plot("Position", "°", T.ACCENT2)
        self.verify_plot.setLabel("bottom", "t (s)", color=T.MUTED)
        vc.lay.addWidget(self.verify_plot, 1)
        g.addWidget(vc, 1, 1)

        # tables
        gc = Card("Gains", "⚙")
        self.gain_table = QTableWidget(6, 2)
        self.gain_table.setHorizontalHeaderLabels(["Gain", "Value"])
        for i, n in enumerate(["POS Kp (duty/°)", "POS Ki (duty/°·s)", "POS Kd (duty·s/°)",
                               "VEL Kp (duty·s/°)", "VEL Ki (duty/°)", "Friction comp. (duty)"]):
            self.gain_table.setItem(i, 0, QTableWidgetItem(n))
            self.gain_table.setItem(i, 1, QTableWidgetItem("—"))
        self._table_style(self.gain_table)
        gc.lay.addWidget(self.gain_table)
        g.addWidget(gc, 2, 0)

        rc = Card("Verification results", "✓")
        self.verify_table = QTableWidget(0, 8)
        self.verify_table.setHorizontalHeaderLabels(["Attempt", "Target °", "Final", "Err cnt",
                                                     "Err °", "Err %", "Over. °", "Result"])
        self._table_style(self.verify_table)
        rc.lay.addWidget(self.verify_table)
        g.addWidget(rc, 2, 1)

        lc = Card("Log", "≡")
        self.tune_log = QPlainTextEdit(); self.tune_log.setReadOnly(True); self.tune_log.setMaximumBlockCount(2000)
        lc.lay.addWidget(self.tune_log)
        g.addWidget(lc, 3, 0, 1, 2)
        g.setRowStretch(1, 5); g.setRowStretch(2, 4); g.setRowStretch(3, 2)
        g.setColumnStretch(0, 1); g.setColumnStretch(1, 1)

        b = self.bridge
        b.tune_log.connect(self._tune_on_log)
        b.tune_stage.connect(self._tune_on_stage)
        b.tune_sysid.connect(self._tune_on_sysid)
        b.tune_model.connect(self._tune_on_model)
        b.tune_gains.connect(self._tune_on_gains)
        b.tune_verify.connect(self._tune_on_verify)
        b.tune_trace.connect(self._tune_on_trace)
        b.tune_finished.connect(self._tune_on_finished)
        return page

    # ------------------------------------------------------------ Settings page
    def _page_settings(self) -> QWidget:
        page = QWidget(); page.setObjectName("page")
        g = QGridLayout(page); g.setContentsMargins(28, 24, 28, 24); g.setSpacing(20)

        pc = Card("Driver parameters", "⚙")
        bar = QHBoxLayout()
        for text, fn, tip in (("Reload", self._params_reload, "Read all parameters from the driver"),
                              ("Write changes", self._params_write, "Write edited cells to the driver (RAM)"),
                              ("Save to flash", lambda: self._cmd(self.dev.save, desc="SAVE", ok_msg="Saved to flash"),
                               "Save parameters to flash (while the H-bridge is not running)"),
                              ("Defaults", self._params_defaults, "Load default values (not saved)"),
                              ("Reboot", self._reboot, "REBOOT driver")):
            bt = QPushButton(text); bt.setToolTip(tip); bt.clicked.connect(fn)
            bar.addWidget(bt)
        bar.addStretch(1)
        pc.lay.addLayout(bar)
        self.param_table = QTableWidget(0, 5)
        self.param_table.setHorizontalHeaderLabels(["Parameter", "Value", "Min", "Max", "Description"])
        self._table_style(self.param_table, editable=True)
        hh = self.param_table.horizontalHeader()
        for c, wdt in ((0, 130), (1, 110), (2, 80), (3, 90)):
            hh.setSectionResizeMode(c, QHeaderView.Interactive)
            self.param_table.setColumnWidth(c, wdt)
        hh.setSectionResizeMode(4, QHeaderView.Stretch)
        pc.lay.addWidget(self.param_table, 1)
        g.addWidget(pc, 0, 0, 2, 1)

        cc = Card("CAN connection (python-can)", "⇄")
        form = QGridLayout()
        self.can_iface = QComboBox(); self.can_iface.setEditable(True)
        self.can_iface.addItems(["slcan", "pcan", "socketcan", "kvaser", "ixxat", "gs_usb", "canalystii", "seeedstudio"])
        self.can_chan = QLineEdit("COM5"); self.can_chan.setToolTip("e.g. COM5 (slcan), PCAN_USBBUS1 (pcan), can0 (socketcan)")
        self.can_rate = QComboBox(); self.can_rate.addItems(["500000", "1000000", "250000", "125000"])
        self.can_node = QSpinBox(); self.can_node.setRange(1, 63); self.can_node.setValue(1)
        for i, (lab, w_) in enumerate((("Interface", self.can_iface), ("Channel", self.can_chan),
                                       ("Bitrate", self.can_rate), ("Node", self.can_node))):
            form.addWidget(QLabel(lab), i, 0); form.addWidget(w_, i, 1)
        cc.lay.addLayout(form)
        self.can_btn = QPushButton("Connect over CAN")
        self.can_btn.clicked.connect(self._connect_can)
        cc.lay.addWidget(self.can_btn)
        note = QLabel("Note: the V1 firmware keeps CAN disabled until the HEXT crystal is enabled (see README).")
        note.setWordWrap(True); note.setObjectName("muted")
        cc.lay.addWidget(note)
        g.addWidget(cc, 0, 1)

        con = Card("Text command console", ">_")
        self.console = QPlainTextEdit(); self.console.setReadOnly(True); self.console.setMaximumBlockCount(3000)
        con.lay.addWidget(self.console, 1)
        il = QHBoxLayout()
        self.console_in = QLineEdit(); self.console_in.setPlaceholderText("e.g. STATUS, GET GAINS, CFG OC_PEAK 6, HELP")
        self.console_in.returnPressed.connect(self._console_send)
        sb = QPushButton("Send"); sb.clicked.connect(self._console_send)
        il.addWidget(self.console_in, 1); il.addWidget(sb)
        con.lay.addLayout(il)
        g.addWidget(con, 1, 1)
        g.setColumnStretch(0, 3); g.setColumnStretch(1, 2)
        g.setRowStretch(1, 1)
        return page

    def _page_about(self) -> QWidget:
        page = QWidget(); page.setObjectName("page")
        v = QVBoxLayout(page); v.setContentsMargins(28, 24, 28, 24)
        c = Card("About", "ⓘ")
        row = QHBoxLayout(); row.addWidget(Logo(70)); row.addSpacing(20)
        t = QLabel(
            f"<h2>{APP_NAME} v{APP_VERSION}</h2>"
            "<p>Motor Control Console for the <b>DangyDrv</b> driver (AT32F423CBT7, H-bridge with 2× IR2104, "
            "shunt current sensing + MCP6002, encoder, UART/CAN).</p>"
            "<p>Target motor: JGB37-555 24 V, 1:131, encoder 11 PPR → 5764 counts per output revolution.</p>"
            "<p><b>Modes:</b> OPEN (duty %), CUR (A), VEL (rpm), POS (°).<br>"
            "<b>Buttons:</b> Start = ENABLE · Pause = BRAKE · Stop = DISABLE (coast).<br>"
            "<b>Auto-PID</b> only runs from the GUI (binary protocol).</p>"
            "<p>Protocol: docs/PROTOCOL.md</p>")
        t.setWordWrap(True); t.setTextFormat(Qt.RichText)
        row.addWidget(t, 1)
        c.lay.addLayout(row)
        self.about_dev = QLabel(""); self.about_dev.setObjectName("muted")
        c.lay.addWidget(self.about_dev)
        c.lay.addStretch(1)
        v.addWidget(c)
        v.addStretch(1)
        return page

    def _table_style(self, t: QTableWidget, editable: bool = False) -> None:
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(26)
        t.setAlternatingRowColors(True)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        t.setSelectionBehavior(QAbstractItemView.SelectRows)
        if not editable:
            t.setEditTriggers(QAbstractItemView.NoEditTriggers)

    # ------------------------------------------------------------ connection
    def _refresh_ports(self) -> None:
        cur = self.port_combo.currentText()
        self.port_combo.clear()
        ports = list_serial_ports()
        self.port_combo.addItems(ports)
        if cur:
            self.port_combo.setCurrentText(cur)

    def _toggle_connect(self) -> None:
        if self.dev.connected:
            self._disconnect()
            return
        port = self.port_combo.currentText().strip()
        if not port:
            self._toast_error("No COM port selected")
            return
        tcp = parse_tcp(port)
        if tcp:
            self._connect(TcpTransport(*tcp), f"RTT over ST-Link ({tcp[0]}:{tcp[1]})")
        else:
            self._connect(SerialTransport(port, int(self.baud_combo.currentText())), f"UART {port}")

    def _connect_can(self) -> None:
        if self.dev.connected:
            self._disconnect()
        tr = CanTransport(self.can_iface.currentText(), self.can_chan.text().strip(),
                          int(self.can_rate.currentText()), self.can_node.value())
        self._connect(tr, f"CAN {self.can_iface.currentText()}:{self.can_chan.text()} node {self.can_node.value()}")

    def _connect(self, transport, label: str) -> None:
        self.connect_btn.setEnabled(False)
        self.conn_label.setText("Connecting…")

        def work():
            self.dev.connect(transport)
            self.dev.stream(int(self.rate_combo.currentText()))
            return label

        def ok(lbl):
            self.connect_btn.setEnabled(True)
            self._set_connected(True, lbl)
            self._fill_params()

        def fail(msg):
            self.connect_btn.setEnabled(True)
            self._set_connected(False)

        self._cmd(work, on_ok=ok, on_fail=fail, desc="Connect")

    def _disconnect(self) -> None:
        if self.tuner and self.tuner.thread and self.tuner.thread.is_alive():
            self.tuner.abort()
        try:
            if self.dev.connected:
                self.dev.stream(0)
        except Exception:
            pass
        self.dev.disconnect()
        self._set_connected(False)

    def _on_disconnected(self, reason: str) -> None:
        self._set_connected(False)
        self._toast_error(f"Connection lost: {reason}")

    def _set_connected(self, on: bool, label: str = "") -> None:
        self.conn_dot.set_color(T.GREEN if on else T.MUTED)
        self.sb_dot.set_color(T.GREEN if on else T.MUTED)
        self.conn_label.setText("Connected" if on else "Disconnected")
        self.conn_label.setStyleSheet(f"color:{T.GREEN if on else T.MUTED}; font-size:15px;")
        self.connect_btn.setText("Disconnect" if on else "Connect")
        self.fw_label.setText(f"fw v{self.dev.version}" if on else "")
        self.sb_link.setText(label if on else "UART / CAN – not connected")
        for w_ in self.control_widgets + [self.tune_btn]:
            w_.setEnabled(on)
        if not on:
            self.last_t = None
            self._show_state("OFFLINE")
            self.about_dev.setText("")
        else:
            self.about_dev.setText(f"Device: DangyDrv fw v{self.dev.version}, hw rev {getattr(self.dev, 'hw_rev', '?')}, "
                                   f"{len(self.dev.params)} parameters")
        self.buf.clear()
        self.t_offset = None

    def _heartbeat(self) -> None:
        # warn when no telemetry is received
        if self.dev.connected and self.last_rx and time.monotonic() - self.last_rx > 1.5:
            self.sb_msg.setText("⚠ no telemetry received")

    # ------------------------------------------------------------ background commands
    def _cmd(self, fn: Callable, on_ok: Callable = None, on_fail: Callable = None, desc: str = "",
             ok_msg: str = "") -> None:
        if not self.dev.connected and desc != "Connect":
            self._toast_error("Not connected")
            return

        def job():
            try:
                res = fn()
                if ok_msg:
                    self.bridge.cmd_done.emit(lambda _r: self.sb_msg.setText(ok_msg), None)
                self.bridge.cmd_done.emit(on_ok, res)
            except P.DeviceError as e:
                self.bridge.cmd_error.emit(f"{desc}: {self._err_hint(e)}")
                if on_fail:
                    self.bridge.cmd_done.emit(on_fail, str(e))
            except Exception as e:
                self.bridge.cmd_error.emit(f"{desc}: {e}")
                if on_fail:
                    self.bridge.cmd_done.emit(on_fail, str(e))

        self.pool.submit(job)

    @staticmethod
    def _err_hint(e: P.DeviceError) -> str:
        hints = {"NO_GAINS": "no PID gains for this mode (run Auto-PID or enter them manually)",
                 "FAULT_ACTIVE": "driver is in FAULT, press Clear fault",
                 "BAD_STATE": "not possible in the current state",
                 "BUSY": "busy / fault cannot be cleared yet (waiting for I²t to decay)",
                 "RANGE": "value out of range", "FLASH": "flash write failed"}
        return f"{e.name} – {hints.get(e.name, '')}".rstrip(" –")

    def _toast_error(self, msg: str) -> None:
        self.sb_msg.setText(f"⚠ {msg}")
        self.sb_msg.setStyleSheet(f"color:{T.RED};")
        QTimer.singleShot(6000, lambda: (self.sb_msg.setText(""), self.sb_msg.setStyleSheet("")))

    # ------------------------------------------------------------ control
    def _mode_changed(self, idx: int) -> None:
        labels = ["Target Duty", "Target Current", "Target Velocity", "Target Position"]
        sfx = [" %", " A", " rpm", " °"]
        defaults = [20.0, 0.5, 20.0, 90.0]
        self.target_label.setText(labels[idx])
        self.target_spin.setSuffix(sfx[idx])
        self.target_spin.setValue(defaults[idx])
        self.goto_btn.setText("⌖  Go To" if idx == 3 else "✓  Set")

    def _start(self) -> None:
        m, v = self.mode_combo.currentIndex(), self.target_spin.value()

        def work():
            self.dev.set_mode_target(m, v)
            self.dev.enable()
        self._cmd(work, desc="Start")

    def _goto(self) -> None:
        m, v = self.mode_combo.currentIndex(), self.target_spin.value()
        self._cmd(lambda: self.dev.set_mode_target(m, v), desc="Set target")

    # ------------------------------------------------------------ telemetry
    def _on_telemetry(self, t: P.Telemetry) -> None:
        self.last_t = t
        self.last_rx = time.monotonic()
        ts = t.ms / 1000.0
        if self.t_offset is None or ts < (self.buf[-1][0] if self.buf else 0):
            self.t_offset = ts
            self.buf.clear()
        self.buf.append((ts, t.pos_deg, t.pos_ref_deg, t.vel_rpm, t.current_a, t.duty * 100.0))
        if self.recording:
            self.recording.writerow([t.ms, t.state_name, t.mode_name, f"{t.pos_deg:.4f}", f"{t.vel_rpm:.3f}",
                                     f"{t.current_a:.4f}", f"{t.duty:.4f}", f"{t.target:.4f}",
                                     f"{t.pos_ref_deg:.4f}", f"{t.faults:04X}"])

    def _show_state(self, name: str) -> None:
        c = T.STATE_COLORS.get(name, T.MUTED)
        self.state_dot.set_color(c)
        self.state_text.setText(T.STATE_TEXT.get(name, name))
        self.state_text.setStyleSheet(f"color:{c};")

    def _refresh_plots(self) -> None:
        t = self.last_t
        if t is not None:
            self._show_state(t.state_name)
            unit = P.MODE_UNITS[t.mode] if t.mode < 4 else ""
            self.mode_text.setText(f"Mode {t.mode_name}  ·  target {t.target:.2f} {unit}"
                                   + ("  ·  in position" if t.in_position else ""))
            s = int(t.ms / 1000)
            self.uptime.setText(f"{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}")
            self.gauge.set_value(t.pos_deg, t.target if t.mode == 3 else None)
            self.vel_card.set(f"{t.vel_rpm:.1f}")
            self.cur_card.set(f"{t.current_a:.2f}")
            if t.faults:
                self.fault_text.setText("FAULT: " + ", ".join(P.fault_descriptions(t.faults)))
                self.fault_banner.show()
            else:
                self.fault_banner.hide()
            self.sb_tuned.setText("●  PID: tuned" if t.tuned else "○  PID: not tuned")
            self.sb_tuned.setStyleSheet(f"color:{T.GREEN if t.tuned else T.MUTED};")
        if not self.buf:
            return
        arr = np.asarray(self.buf)
        arr[np.abs(arr) < 1e-6] = 0.0
        t_now = arr[-1, 0]
        sel = arr[arr[:, 0] >= t_now - self.window_s]
        x = sel[:, 0] - t_now
        self.home_plots["pos"][1].setData(x, sel[:, 1])
        self.home_ref_curve.setData(x, sel[:, 2])
        self.home_plots["rpm"][1].setData(x, sel[:, 3])
        self.home_plots["amp"][1].setData(x, sel[:, 4])
        if not self.pause_plot_btn.isChecked() and self.stack.currentIndex() == 1:
            self.tel_plots["pos"][1].setData(x, sel[:, 1])
            self.tel_ref_curve.setData(x, sel[:, 2])
            self.tel_plots["rpm"][1].setData(x, sel[:, 3])
            self.tel_plots["amp"][1].setData(x, sel[:, 4])
            self.tel_plots["duty"][1].setData(x, sel[:, 5])
            self.tel_plots["pos"][0].setXRange(-self.window_s, 0, padding=0)
        self.home_plots["pos"][0].setXRange(-self.window_s, 0, padding=0)

    def _set_window(self, key: str) -> None:
        self.window_s = self.WINDOWS.get(key, 10.0)
        idx = list(self.WINDOWS).index(key) if key in self.WINDOWS else 1
        self.win_group.button(idx).setChecked(True)
        if self.win_combo2.currentText() != key:
            self.win_combo2.setCurrentText(key)

    def _toggle_record(self, on: bool) -> None:
        if on:
            fn, _ = QFileDialog.getSaveFileName(self, "Record telemetry", time.strftime("telemetry_%Y%m%d_%H%M%S.csv"),
                                                "CSV (*.csv)")
            if not fn:
                self.rec_btn.setChecked(False)
                return
            self.rec_file = open(fn, "w", newline="")
            self.recording = csv.writer(self.rec_file)
            self.recording.writerow(["ms", "state", "mode", "pos_deg", "vel_rpm", "current_a", "duty", "target",
                                     "pos_ref_deg", "faults"])
            self.rec_btn.setText("■ Stop recording")
        else:
            self.recording = None
            if self.rec_file:
                self.rec_file.close()
                self.rec_file = None
            self.rec_btn.setText("● Record CSV")

    def _on_text_line(self, s: str) -> None:
        self.console.appendPlainText(s)

    def _console_send(self) -> None:
        line = self.console_in.text().strip()
        if not line:
            return
        self.console.appendPlainText(f"> {line}")
        self.console_in.clear()
        try:
            self.dev.send_text(line)
        except Exception as e:
            self._toast_error(str(e))

    # ------------------------------------------------------------ parameters
    def _fill_params(self) -> None:
        t = self.param_table
        t.blockSignals(True)
        t.setRowCount(len(self.dev.params))
        for r, p in enumerate(self.dev.params):
            items = [QTableWidgetItem(p.name), QTableWidgetItem(f"{p.value:.6g}"),
                     QTableWidgetItem(f"{p.vmin:.6g}"), QTableWidgetItem(f"{p.vmax:.6g}"),
                     QTableWidgetItem(PARAM_HELP.get(p.name, ""))]
            for c, it in enumerate(items):
                if c != 1:
                    it.setFlags(it.flags() & ~Qt.ItemIsEditable)
                if "PLACEHOLDER" in PARAM_HELP.get(p.name, ""):
                    it.setForeground(pg.mkColor(T.YELLOW))
                t.setItem(r, c, it)
        t.blockSignals(False)

    def _params_reload(self) -> None:
        self._cmd(self.dev.load_params, on_ok=lambda _: self._fill_params(), desc="Read parameters")

    def _params_write(self) -> None:
        changes = []
        for r, p in enumerate(self.dev.params):
            it = self.param_table.item(r, 1)
            try:
                v = float(it.text())
            except (ValueError, AttributeError):
                self._toast_error(f"{p.name}: invalid value")
                return
            if abs(v - p.value) > 1e-9 * max(1.0, abs(p.value)):
                changes.append((p.pid, v))

        def work():
            for pid, v in changes:
                self.dev.param_set(pid, v)
            return len(changes)
        self._cmd(work, on_ok=lambda n: (self._fill_params(), self.sb_msg.setText(f"Wrote {n} parameters (not saved to flash)")),
                  desc="Write parameters")

    def _params_defaults(self) -> None:
        if QMessageBox.question(self, APP_NAME, "Load default values for all parameters (including PID)?") \
                == QMessageBox.Yes:
            self._cmd(self.dev.defaults, on_ok=lambda _: self._fill_params(), desc="DEFAULTS")

    def _reboot(self) -> None:
        if QMessageBox.question(self, APP_NAME, "Reboot the driver?") == QMessageBox.Yes:
            self._cmd(self.dev.reboot, desc="REBOOT", ok_msg="Driver is rebooting")

    # ------------------------------------------------------------ auto-PID
    def _tune_start(self) -> None:
        if not self.dev.connected:
            return
        if QMessageBox.question(self, APP_NAME, "Auto-PID will turn the motor many revolutions in both directions.\n"
                                                "Make sure the shaft can turn freely and safely. Start?") != QMessageBox.Yes:
            return
        self.tune_log.clear()
        self.verify_table.setRowCount(0)
        self.verify_plot.clear()
        for c in (self.sysid_meas, self.sysid_model, self.sysid_duty):
            c.setData([], [])
        b = self.bridge
        cb = TuneCallbacks(log=b.tune_log.emit, stage=b.tune_stage.emit, sysid=b.tune_sysid.emit,
                           model=b.tune_model.emit, gains=b.tune_gains.emit, verify=b.tune_verify.emit,
                           move_trace=b.tune_trace.emit, finished=b.tune_finished.emit)
        from .autotune import TuneConfig
        self.tuner = AutoTuner(self.dev, cb, TuneConfig(max_attempts=self.tune_attempts.value()))
        self.tune_btn.setEnabled(False)
        self.tune_abort_btn.setEnabled(True)
        for w_ in self.control_widgets:
            w_.setEnabled(False)
        self.tuner.start()

    def _tune_abort(self) -> None:
        if self.tuner:
            self.tuner.abort()
            self.tune_stage.setText("Cancelling…")

    def _tune_on_log(self, s: str) -> None:
        self.tune_log.appendPlainText(time.strftime("%H:%M:%S  ") + s)

    def _tune_on_stage(self, name: str, pct: int) -> None:
        self.tune_stage.setText(name)
        self.tune_prog.setValue(pct)

    def _tune_on_sysid(self, d: dict) -> None:
        self.sysid_meas.setData(d["t"], d["vel_meas_rpm"])
        self.sysid_model.setData(d["t"], d["vel_model_rpm"])
        self.sysid_duty.setData(d["t"], d["duty"] * 50.0)
        self.sysid_plot.setLabel("bottom", "t (s)", color=T.MUTED)

    def _tune_on_model(self, m: Model) -> None:
        self.tf_label.setText(m.tf_str())
        self.model_label.setText(f"K = {m.K:.1f} °/s/duty   ·   τ = {m.tau * 1000:.1f} ms   ·   friction ≈ {m.F:.3f} duty"
                                 f"   ·   R² = {m.r2_vel:.3f}   ·   RMS angle = {m.rms_pos_deg:.2f}°")

    def _tune_on_gains(self, g: Gains, attempt: int) -> None:
        for i, v in enumerate((g.pos_kp, g.pos_ki, g.pos_kd, g.vel_kp, g.vel_ki, g.friction)):
            self.gain_table.setItem(i, 1, QTableWidgetItem(f"{v:.5g}"))
        self.verify_plot.clear()

    def _tune_on_trace(self, d: dict) -> None:
        colors = [T.ACCENT2, T.GREEN, T.ORANGE, T.PURPLE, T.YELLOW]
        c = colors[int(d["target"] // 45) % len(colors)]
        self.verify_plot.plot(d["t"], d["pos_deg"], pen=pg.mkPen(c, width=2))
        self.verify_plot.plot([d["t"][0], d["t"][-1]], [d["target"], d["target"]],
                              pen=pg.mkPen(c, width=1, style=Qt.DashLine))

    def _tune_on_verify(self, r: VerifyResult, attempt: int) -> None:
        t = self.verify_table
        row = t.rowCount()
        t.insertRow(row)
        vals = [str(attempt), f"{r.target_deg:.0f}", str(r.final_counts), f"{r.err_counts:+.2f}",
                f"{r.err_deg:+.4f}", f"{r.err_pct:.3f}", f"{r.overshoot_deg:.2f}", "PASS" if r.passed else "FAIL"]
        for c, v in enumerate(vals):
            it = QTableWidgetItem(v)
            if c == 7:
                it.setForeground(pg.mkColor(T.GREEN if r.passed else T.RED))
            t.setItem(row, c, it)
        t.scrollToBottom()

    def _tune_on_finished(self, ok: bool, msg: str) -> None:
        self._tune_on_log(msg)
        self.tune_stage.setText(("✓ " if ok else "✗ ") + msg)
        self.tune_stage.setStyleSheet(f"font-size:15px; color:{T.GREEN if ok else T.RED};")
        self.tune_btn.setEnabled(self.dev.connected)
        self.tune_abort_btn.setEnabled(False)
        for w_ in self.control_widgets:
            w_.setEnabled(self.dev.connected)
        if self.dev.connected:
            self._params_reload()

    # ------------------------------------------------------------
    def closeEvent(self, e):
        try:
            self._disconnect()
        except Exception:
            pass
        self.pool.shutdown(wait=False)
        super().closeEvent(e)


def main() -> None:
    import sys
    pg.setConfigOptions(antialias=True)
    app = QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setStyleSheet(T.QSS)
    f = QFont(); f.setPointSize(10)
    app.setFont(f)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())
