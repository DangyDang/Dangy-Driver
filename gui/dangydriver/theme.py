"""Colours + stylesheet (dark interface, DangyDriver design)."""

BG = "#0a1120"
BG2 = "#0d1628"
CARD = "#111b2f"
CARD2 = "#16223a"
BORDER = "#1f2c47"
TEXT = "#e6edf7"
MUTED = "#8b9bb7"
ACCENT = "#2f7cf6"
ACCENT2 = "#4c93ff"
GREEN = "#3ddc84"
ORANGE = "#f5a03a"
RED = "#e5484d"
YELLOW = "#f2c94c"
PURPLE = "#a78bfa"

STATE_COLORS = {
    "BOOT": MUTED, "IDLE": ACCENT2, "RUN": GREEN, "BRAKE": ORANGE,
    "CALIB": YELLOW, "FAULT": RED, "OFFLINE": MUTED,
}

STATE_TEXT = {
    "BOOT": "Booting", "IDLE": "Idle", "RUN": "Running", "BRAKE": "Braking",
    "CALIB": "Auto-PID", "FAULT": "Fault", "OFFLINE": "Offline",
}

QSS = f"""
* {{ font-family: "Segoe UI", "Inter", "Noto Sans", "DejaVu Sans", sans-serif; color: {TEXT}; }}
QMainWindow, QWidget#root {{ background: {BG}; }}
QWidget#page {{ background: {BG}; }}
QFrame#header {{ background: {BG2}; border-bottom: 1px solid #1a3b74; }}
QFrame#sidebar {{ background: {BG2}; border-right: 1px solid {BORDER}; }}
QFrame#statusbar {{ background: {BG2}; border-top: 1px solid {BORDER}; }}
QFrame#card {{ background: {CARD}; border: 1px solid {BORDER}; border-radius: 14px; }}
QFrame#faultBanner {{ background: #3a1518; border: 1px solid {RED}; border-radius: 10px; }}
QLabel {{ background: transparent; }}
QLabel#brand {{ font-size: 24px; font-weight: 600; }}
QLabel#subtitle {{ color: {MUTED}; font-size: 15px; }}
QLabel#cardTitle {{ font-size: 16px; font-weight: 600; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#bigValue {{ font-size: 40px; font-weight: 600; }}
QLabel#unit {{ color: {MUTED}; font-size: 15px; }}
QLabel#stateText {{ font-size: 44px; font-weight: 700; }}
QLabel#uptime {{ font-size: 26px; font-weight: 500; }}

QPushButton {{
    background: {CARD2}; border: 1px solid {BORDER}; border-radius: 10px;
    padding: 8px 14px; font-size: 14px;
}}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:pressed {{ background: #1b2a48; }}
QPushButton:disabled {{ color: #56627a; border-color: #1a2438; }}
QPushButton#primary {{ background: {ACCENT}; border: 1px solid {ACCENT2}; font-weight: 600; }}
QPushButton#primary:hover {{ background: {ACCENT2}; }}
QPushButton#primary:disabled {{ background: #1d3560; color: #7d8db0; }}
QPushButton#danger {{ background: #3a1518; border: 1px solid {RED}; color: #ff6b70; font-weight: 600; }}
QPushButton#danger:hover {{ background: #4a1a1e; }}
QPushButton#big {{ font-size: 17px; padding: 12px 18px; }}

QPushButton#nav {{
    background: transparent; border: none; border-radius: 10px; text-align: left;
    padding: 14px 18px; font-size: 15px; color: {MUTED};
}}
QPushButton#nav:hover {{ color: {TEXT}; background: #132036; }}
QPushButton#nav:checked {{ color: {TEXT}; background: #15305e; border-left: 4px solid {ACCENT2}; }}

QPushButton#seg {{ background: transparent; border: none; border-radius: 14px; padding: 6px 14px; color: {MUTED}; }}
QPushButton#seg:checked {{ background: {ACCENT}; color: white; }}

QComboBox, QLineEdit, QDoubleSpinBox, QSpinBox {{
    background: {BG2}; border: 1px solid {BORDER}; border-radius: 8px; padding: 6px 10px; font-size: 14px;
    selection-background-color: {ACCENT};
}}
QComboBox:hover, QLineEdit:hover, QDoubleSpinBox:hover, QSpinBox:hover {{ border-color: {ACCENT}; }}
QComboBox QAbstractItemView {{ background: {CARD}; border: 1px solid {BORDER}; selection-background-color: {ACCENT}; }}
QDoubleSpinBox#targetSpin {{ font-size: 18px; padding: 8px 12px; }}

QTableWidget {{
    background: {CARD}; border: none; gridline-color: {BORDER}; font-size: 13px;
    alternate-background-color: #13203a;
}}
QHeaderView::section {{ background: {CARD2}; color: {MUTED}; border: none; border-bottom: 1px solid {BORDER}; padding: 6px; }}
QTableWidget::item:selected {{ background: #1d3560; }}
QPlainTextEdit {{ background: {BG2}; border: 1px solid {BORDER}; border-radius: 8px; font-family: "Consolas", "DejaVu Sans Mono", monospace; font-size: 12px; }}
QProgressBar {{ background: {BG2}; border: 1px solid {BORDER}; border-radius: 6px; height: 12px; text-align: center; font-size: 11px; }}
QProgressBar::chunk {{ background: {ACCENT}; border-radius: 6px; }}
QScrollBar:vertical {{ background: {BG2}; width: 10px; }}
QScrollBar::handle:vertical {{ background: {BORDER}; border-radius: 5px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QToolTip {{ background: {CARD2}; border: 1px solid {BORDER}; color: {TEXT}; }}
"""
