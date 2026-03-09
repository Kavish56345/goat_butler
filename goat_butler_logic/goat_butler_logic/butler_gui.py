#!/usr/bin/env python3
"""
butler_gui.py
GoAt Butler Robot — Operator GUI Control Panel  (PySide6 edition)

A PySide6-based ROS2 node giving the restaurant host a visual panel to:
  • Send single or multi-table orders               (M1, M5)
  • Confirm robot arrival at kitchen / table        (M2, M3, M6)
  • Skip a specific table                           (M7)
  • Cancel the current delivery run                 (M4)

ROS2 Interfaces:
  Publish:
    /order   goat_butler_interfaces/msg/Order  — new order
    /skip    std_msgs/msg/String               — skip a table
    /cancel  std_msgs/msg/Empty                — cancel run
  Service client:
    /confirm goat_butler_interfaces/srv/Confirm — confirm arrival
  Subscribe:
    /butler_status std_msgs/msg/String         — live BT status → Activity Log

Threading model
───────────────
PySide6 owns the event loop.  ROS2 is ticked via a QTimer every 10 ms
(rclpy.spin_once with timeout=0 so it never blocks).  No background threads.
Service calls are issued async and polled through the same spin timer.
This completely avoids the Tkinter SIGINT/segfault issues.
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QTextEdit,
    QCheckBox, QGroupBox, QMessageBox, QFrame,
)
from PySide6.QtCore import QTimer, Qt
from PySide6.QtGui import QFont, QColor, QPalette

from std_msgs.msg import String, Empty
from goat_butler_interfaces.msg import Order
from goat_butler_interfaces.srv import Confirm


# ─────────────────────────────────────────────────────────────────────────────
# Colour palette
# ─────────────────────────────────────────────────────────────────────────────
C = {
    'bg':      '#1a1a2e',
    'panel':   '#16213e',
    'header':  '#0f3460',
    'order':   '#4caf50',
    'confirm': '#2196f3',
    'skip':    '#ff9800',
    'cancel':  '#f44336',
    'text':    '#e0e0e0',
    'subtext': '#90a4ae',
    'log_bg':  '#0d1117',
    'log_fg':  '#a5d6a7',
    'badge_idle':    '#37474f',
    'badge_running': '#1565c0',
    'badge_ok':      '#2e7d32',
    'badge_warn':    '#e65100',
}

# ─────────────────────────────────────────────────────────────────────────────
# Stylesheet helpers
# ─────────────────────────────────────────────────────────────────────────────
APP_STYLE = f"""
QMainWindow, QWidget {{
    background-color: {C['bg']};
    color: {C['text']};
    font-family: "Helvetica Neue", Helvetica, Arial, sans-serif;
}}
QGroupBox {{
    background-color: {C['panel']};
    color: {C['subtext']};
    border: 1px solid #2a2a4a;
    border-radius: 6px;
    margin-top: 8px;
    font-size: 10px;
    font-style: italic;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    subcontrol-position: top center;
    padding: 0 6px;
}}
QCheckBox {{
    color: {C['text']};
    font-size: 11px;
    spacing: 6px;
}}
QCheckBox::indicator {{
    width: 14px; height: 14px;
    border: 1px solid {C['subtext']};
    border-radius: 3px;
    background-color: {C['header']};
}}
QCheckBox::indicator:checked {{
    background-color: {C['order']};
    border-color: {C['order']};
}}
QTextEdit {{
    background-color: {C['log_bg']};
    color: {C['log_fg']};
    font-family: "Courier New", Courier, monospace;
    font-size: 9px;
    border: none;
    border-radius: 4px;
}}
"""


def _btn(text: str, color: str, slot, width: int = 0, height: int = 32) -> QPushButton:
    """Create a flat, coloured action button."""
    b = QPushButton(text)
    b.setCursor(Qt.PointingHandCursor)
    b.setFixedHeight(height)
    if width:
        b.setFixedWidth(width)
    b.setStyleSheet(
        f"QPushButton {{"
        f"  background-color: {color};"
        f"  color: white;"
        f"  font-weight: bold;"
        f"  font-size: 10px;"
        f"  border: none;"
        f"  border-radius: 5px;"
        f"  padding: 0 10px;"
        f"}}"
        f"QPushButton:hover {{"
        f"  background-color: {color}dd;"
        f"}}"
        f"QPushButton:pressed {{"
        f"  background-color: {color}99;"
        f"}}"
    )
    b.clicked.connect(slot)
    return b


# ─────────────────────────────────────────────────────────────────────────────
# ROS2 node  (pure ROS, no Qt imports)
# ─────────────────────────────────────────────────────────────────────────────
class ButlerGUINode(Node):
    def __init__(self):
        super().__init__('butler_gui')

        self.order_pub  = self.create_publisher(Order,  '/order',  10)
        self.skip_pub   = self.create_publisher(String, '/skip',   10)
        self.cancel_pub = self.create_publisher(Empty,  '/cancel', 10)

        self.latest_status: str = ''
        self.create_subscription(
            String, '/butler_status',
            lambda msg: setattr(self, 'latest_status', msg.data),
            10)

        self.get_logger().info('Butler GUI node started.')

    # ── Publishers ────────────────────────────────────────────────────────────

    def send_order(self, table_ids: list):
        msg = Order()
        msg.table_ids = table_ids
        msg.status    = 'new'
        self.order_pub.publish(msg)
        self.get_logger().info(f'Order → {table_ids}')

    def send_skip(self, table: str):
        msg = String(); msg.data = table
        self.skip_pub.publish(msg)
        self.get_logger().info(f'Skip → {table}')

    def send_cancel(self):
        self.cancel_pub.publish(Empty())
        self.get_logger().info('Cancel sent.')

    # ── Service call (non-blocking) ───────────────────────────────────────────

    def call_confirm_async(self, location: str):
        """Returns (client, future) or (None, None) if service not available."""
        client = self.create_client(Confirm, '/confirm')
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(f'/confirm not available at {location}')
            return None, None
        req = Confirm.Request()
        req.location_id = location
        future = client.call_async(req)
        return client, future


# ─────────────────────────────────────────────────────────────────────────────
# Status badge widget
# ─────────────────────────────────────────────────────────────────────────────
class StatusBadge(QLabel):
    """Compact, colour-coded status indicator driven by /butler_status text."""
    _KEYWORD_COLORS = {
        'navigating': C['badge_running'],
        'waiting':    C['badge_warn'],
        'confirmed':  C['badge_ok'],
        'cancelled':  C['cancel'],
        'home':       C['badge_ok'],
    }

    def __init__(self):
        super().__init__('● IDLE')
        self.setAlignment(Qt.AlignCenter)
        self._set_color(C['badge_idle'])
        self.setFixedHeight(28)
        self.setFont(QFont('Helvetica', 9, QFont.Bold))

    def update_status(self, text: str):
        display = text.strip() if text else 'IDLE'
        self.setText(f'● {display.upper()}')
        color = C['badge_idle']
        for kw, col in self._KEYWORD_COLORS.items():
            if kw in text.lower():
                color = col
                break
        self._set_color(color)

    def _set_color(self, color: str):
        self.setStyleSheet(
            f'background-color: {color};'
            f'color: white;'
            f'border-radius: 4px;'
            f'padding: 2px 8px;'
        )


# ─────────────────────────────────────────────────────────────────────────────
# Main window
# ─────────────────────────────────────────────────────────────────────────────
TABLES = ['table1', 'table2', 'table3']


class ButlerWindow(QMainWindow):
    def __init__(self, ros_node: ButlerGUINode):
        super().__init__()
        self.node = ros_node
        self._last_status = ''
        self._pending_confirms: list = []   # [(client, future, location, deadline)]

        self.setWindowTitle('GoAt Butler — Operator Panel')
        self.setFixedSize(560, 700)
        self.setStyleSheet(APP_STYLE)

        self._build_ui()

        # ── Timers ────────────────────────────────────────────────────────────
        self._ros_timer = QTimer(self)
        self._ros_timer.timeout.connect(self._ros_spin)
        self._ros_timer.start(10)           # 10 ms → 100 Hz ROS spin

        self._status_timer = QTimer(self)
        self._status_timer.timeout.connect(self._poll_status)
        self._status_timer.start(200)       # 200 ms status poll

        self._confirm_timer = QTimer(self)
        self._confirm_timer.timeout.connect(self._poll_confirms)
        self._confirm_timer.start(50)       # 50 ms confirm poll

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setSpacing(8)
        layout.setContentsMargins(14, 12, 14, 10)

        # ── Header ────────────────────────────────────────────────────────────
        hdr = QLabel('🤖  GoAt Butler Control Panel')
        hdr.setFont(QFont('Helvetica', 15, QFont.Bold))
        hdr.setAlignment(Qt.AlignCenter)
        hdr.setStyleSheet(
            f'color: white; background-color: {C["header"]};'
            f'border-radius: 6px; padding: 10px;'
        )
        layout.addWidget(hdr)

        sub = QLabel('French Door Café — Host Interface')
        sub.setAlignment(Qt.AlignCenter)
        sub.setStyleSheet(f'color: {C["subtext"]}; font-size: 9px;')
        layout.addWidget(sub)

        # ── Status badge ──────────────────────────────────────────────────────
        self.badge = StatusBadge()
        layout.addWidget(self.badge)

        # ── 1. Send Order (M1, M5) ────────────────────────────────────────────
        ord_grp = QGroupBox('📋  Send Order')
        ord_lay = QVBoxLayout(ord_grp)

        # Single-table buttons
        row1 = QHBoxLayout()
        for t in TABLES:
            row1.addWidget(
                _btn(t.upper(), C['order'], lambda _, tbl=t: self._on_order([tbl]))
            )
        ord_lay.addLayout(row1)

        # Multi-table: checkboxes + button  (M5, M6, M7)
        row2 = QHBoxLayout()
        self.checks: dict = {}
        for t in TABLES:
            cb = QCheckBox(t)
            self.checks[t] = cb
            row2.addWidget(cb)
        row2.addStretch()
        row2.addWidget(
            _btn('Send Multi-Order', C['order'], self._on_multi_order, width=130)
        )
        ord_lay.addLayout(row2)
        layout.addWidget(ord_grp)

        # ── 2. Confirm Arrival (M2, M3, M6) ──────────────────────────────────
        cnf_grp = QGroupBox('✅  Confirm Arrival')
        cnf_lay = QHBoxLayout(cnf_grp)
        for loc in ['kitchen'] + TABLES:
            label = 'KITCHEN' if loc == 'kitchen' else loc.upper()
            cnf_lay.addWidget(
                _btn(label, C['confirm'], lambda _, l=loc: self._on_confirm(l))
            )
        layout.addWidget(cnf_grp)

        # ── 3. Skip Table (M7) ────────────────────────────────────────────────
        skp_grp = QGroupBox('⏭️  Skip Table')
        skp_lay = QHBoxLayout(skp_grp)
        for t in TABLES:
            skp_lay.addWidget(
                _btn(f'Skip {t.upper()}', C['skip'], lambda _, tbl=t: self._on_skip(tbl))
            )
        layout.addWidget(skp_grp)

        # ── 4. Cancel (M4) ────────────────────────────────────────────────────
        cnl_grp = QGroupBox('🛑  Cancel')
        cnl_lay = QHBoxLayout(cnl_grp)
        big_cancel = _btn('⛔  CANCEL RUN', C['cancel'], self._on_cancel, height=46)
        big_cancel.setFont(QFont('Helvetica', 11, QFont.Bold))
        cnl_lay.addWidget(big_cancel)
        layout.addWidget(cnl_grp)

        # ── 5. Activity Log (all milestones) ──────────────────────────────────
        log_grp = QGroupBox('📟  Activity Log')
        log_lay = QVBoxLayout(log_grp)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(140)
        log_lay.addWidget(self.log)

        clr_btn = _btn('Clear Log', C['header'], self.log.clear, height=24)
        clr_btn.setFixedWidth(80)
        clr_row = QHBoxLayout()
        clr_row.addStretch()
        clr_row.addWidget(clr_btn)
        log_lay.addLayout(clr_row)
        layout.addWidget(log_grp)

        # ── Footer ────────────────────────────────────────────────────────────
        ftr = QLabel('GoAt Robotics Assessment — Butler Robot v1.0')
        ftr.setAlignment(Qt.AlignCenter)
        ftr.setStyleSheet(f'color: {C["subtext"]}; font-size: 8px;')
        layout.addWidget(ftr)

    # ── Timer callbacks ───────────────────────────────────────────────────────

    def _ros_spin(self):
        """Non-blocking ROS2 spin on the Qt main thread."""
        rclpy.spin_once(self.node, timeout_sec=0)

    def _poll_status(self):
        """Feed /butler_status into the Activity Log and status badge."""
        status = self.node.latest_status
        if status and status != self._last_status:
            self._log(f'[Robot] {status}')
            self.badge.update_status(status)
            self._last_status = status

    def _poll_confirms(self):
        """Check outstanding async /confirm service futures."""
        still_pending = []
        for (client, future, location, deadline) in self._pending_confirms:
            if future.done():
                try:
                    result = future.result()
                    ok = result and result.confirmed
                except Exception:
                    ok = False
                msg = 'Confirmed ✓' if ok else 'Not confirmed (robot not waiting?)'
                self._log(f'{location}: {msg}')
                # client goes out of scope → GC cleans up
            elif time.monotonic() > deadline:
                self._log(f'{location}: Timed out (5 s) waiting for confirm.')
            else:
                still_pending.append((client, future, location, deadline))
        self._pending_confirms = still_pending

    # ── Action handlers ───────────────────────────────────────────────────────

    def _on_order(self, tables: list):
        """Single-table order — M1 / M2 / M3 / M4."""
        self.node.send_order(tables)
        self._log(f'Order sent → {", ".join(tables)}')

    def _on_multi_order(self):
        """Multi-table order — M5 / M6 / M7."""
        tables = [t for t, cb in self.checks.items() if cb.isChecked()]
        if not tables:
            QMessageBox.warning(self, 'No tables selected',
                                'Check at least one table before sending.')
            return
        self.node.send_order(tables)
        self._log(f'Multi-order → {", ".join(tables)}')

    def _on_confirm(self, location: str):
        """
        Confirm robot arrival — used in M2, M3, M6.
        Fires async service call; result polled via _poll_confirms().
        """
        self._log(f'Calling /confirm for {location}...')
        client, future = self.node.call_confirm_async(location)
        if future is None:
            self._log(f'{location}: Service unavailable.')
            return
        deadline = time.monotonic() + 5.0
        self._pending_confirms.append((client, future, location, deadline))

    def _on_skip(self, table: str):
        """Skip a table — M7."""
        self.node.send_skip(table)
        self._log(f'Skip → {table}')

    def _on_cancel(self):
        """Cancel the current run — M4."""
        self.node.send_cancel()
        self._log('⛔  CANCEL RUN sent — robot returning home.')
        self.badge.update_status('Cancelled')

    # ── Logging helper ────────────────────────────────────────────────────────

    def _log(self, msg: str):
        self.log.append(f'▶  {msg}')

    # ── Clean shutdown ────────────────────────────────────────────────────────

    def closeEvent(self, event):
        self._ros_timer.stop()
        self._status_timer.stop()
        self._confirm_timer.stop()
        super().closeEvent(event)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────
def main():
    # Let Qt own SIGINT so it doesn't conflict with ROS2's signal handling
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    ros_node = ButlerGUINode()

    app = QApplication(sys.argv)
    app.setApplicationName('GoAt Butler')

    window = ButlerWindow(ros_node)
    window.show()

    try:
        sys.exit(app.exec())
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            ros_node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
