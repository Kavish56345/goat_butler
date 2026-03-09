#!/usr/bin/env python3
"""
butler_gui.py
GoAt Butler Robot — Operator GUI Control Panel

A tkinter-based ROS2 node that gives the restaurant host a visual
panel to send orders, confirm locations, skip or cancel deliveries.

ROS2 Interfaces used:
  Publish:
    /order   goat_butler_interfaces/msg/Order  — send new orders
    /skip    std_msgs/msg/String               — skip a specific table
    /cancel  std_msgs/msg/Empty                — cancel the current run
  Service client:
    /confirm goat_butler_interfaces/srv/Confirm — confirm robot arrival
"""

import tkinter as tk
from tkinter import ttk, messagebox
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import String, Empty
from goat_butler_interfaces.msg import Order
from goat_butler_interfaces.srv import Confirm


# ─────────────────────────────────────────────────────────────────────────────
# ROS2 Node (runs in a background thread so tkinter main-loop stays responsive)
# ─────────────────────────────────────────────────────────────────────────────
class ButlerGUINode(Node):
    def __init__(self):
        super().__init__('butler_gui')
        self.order_pub  = self.create_publisher(Order,  '/order',  10)
        self.skip_pub   = self.create_publisher(String, '/skip',   10)
        self.cancel_pub = self.create_publisher(Empty,  '/cancel', 10)

        # Latest status string from the BT brain (/butler_status topic)
        self.latest_status: str = ''
        self.create_subscription(
            String, '/butler_status',
            lambda msg: setattr(self, 'latest_status', msg.data),
            10)

        self.get_logger().info('Butler GUI node started.')

    def send_order(self, table_ids: list[str]):
        msg = Order()
        msg.table_ids = table_ids
        msg.status    = 'new'
        self.order_pub.publish(msg)
        self.get_logger().info(f'Order sent -> {table_ids}')

    def send_skip(self, table: str):
        msg = String()
        msg.data = table
        self.skip_pub.publish(msg)
        self.get_logger().info(f'Skip sent -> {table}')

    def send_cancel(self):
        self.cancel_pub.publish(Empty())
        self.get_logger().info('Cancel sent.')

    def call_confirm_async(self, location: str):
        """Returns (client, future) immediately — no blocking, no thread.
        The caller must keep `client` alive until the future resolves.
        rclpy.spin_once() on the Tkinter timer will process the response.
        """
        client = self.create_client(Confirm, '/confirm')
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(
                f'/confirm service not available (robot not at {location}?)')
            return None, None
        req = Confirm.Request()
        req.location_id = location
        future = client.call_async(req)
        return client, future


# ─────────────────────────────────────────────────────────────────────────────
# tkinter GUI
# ─────────────────────────────────────────────────────────────────────────────
TABLES = ['table1', 'table2', 'table3']

COLORS = {
    'bg':        '#1a1a2e',
    'panel':     '#16213e',
    'accent':    '#0f3460',
    'order':     '#4caf50',
    'confirm':   '#2196f3',
    'skip':      '#ff9800',
    'cancel':    '#f44336',
    'text':      '#e0e0e0',
    'subtext':   '#90a4ae',
    'hover_ord': '#66bb6a',
    'hover_cnf': '#42a5f5',
    'hover_skp': '#ffa726',
    'hover_cnl': '#ef5350',
}


def styled_button(parent, text, color, hover_color, command, width=14):
    btn = tk.Button(
        parent,
        text=text,
        command=command,
        bg=color,
        fg='white',
        activebackground=hover_color,
        activeforeground='white',
        relief='flat',
        font=('Helvetica', 10, 'bold'),
        padx=10, pady=6,
        cursor='hand2',
        width=width,
        bd=0,
    )
    btn.bind('<Enter>', lambda e: btn.config(bg=hover_color))
    btn.bind('<Leave>', lambda e: btn.config(bg=color))
    return btn


class ButlerGUI:
    def __init__(self, ros_node: ButlerGUINode):
        self.node = ros_node
        self.root = tk.Tk()
        self.root.title('GoAt Butler — Operator Panel')
        self.root.configure(bg=COLORS['bg'])
        self.root.resizable(False, False)
        self._build_ui()
        self._last_status = ''
        # Start the periodic ROS spin — keeps Tkinter as the main-loop owner
        self.ros_spin_loop()
        # Pipe /butler_status messages into the Activity Log
        self._poll_status()

    def _build_ui(self):
        root = self.root
        pad = {'padx': 10, 'pady': 6}

        # ── Header ────────────────────────────────────────────────────────────
        header = tk.Frame(root, bg=COLORS['accent'], pady=12)
        header.pack(fill='x')
        tk.Label(header, text='🤖  GoAt Butler Control Panel',
                 font=('Helvetica', 16, 'bold'),
                 bg=COLORS['accent'], fg='white').pack()
        tk.Label(header, text='French Door Café — Host Interface',
                 font=('Helvetica', 9), bg=COLORS['accent'],
                 fg=COLORS['subtext']).pack()

        body = tk.Frame(root, bg=COLORS['bg'])
        body.pack(padx=16, pady=12)

        # ── Section title helper ───────────────────────────────────────────────
        def section(parent, title):
            f = tk.LabelFrame(parent, text=f'  {title}  ',
                              bg=COLORS['panel'], fg=COLORS['subtext'],
                              font=('Helvetica', 9, 'italic'),
                              bd=1, relief='groove', labelanchor='n')
            f.pack(fill='x', pady=6)
            return f

        # ── 1. SEND ORDER ─────────────────────────────────────────────────────
        ord_f = section(body, '📋  Send Order')
        row = tk.Frame(ord_f, bg=COLORS['panel'])
        row.pack(pady=8)

        for t in TABLES:
            styled_button(row, t.upper(), COLORS['order'], COLORS['hover_ord'],
                          lambda tbl=t: self._on_order([tbl])).pack(
                          side='left', padx=4)

        # Multi-table order
        multi_f = tk.Frame(ord_f, bg=COLORS['panel'])
        multi_f.pack(pady=(0, 8))
        self.checks = {}
        for t in TABLES:
            var = tk.BooleanVar()
            self.checks[t] = var
            tk.Checkbutton(multi_f, text=t, variable=var,
                           bg=COLORS['panel'], fg=COLORS['text'],
                           selectcolor=COLORS['accent'],
                           activebackground=COLORS['panel'],
                           font=('Helvetica', 9)).pack(side='left', padx=6)
        styled_button(multi_f, 'Send Multi-Order', COLORS['order'],
                      COLORS['hover_ord'],
                      self._on_multi_order, width=16).pack(side='left', padx=8)

        # ── 2. CONFIRM ────────────────────────────────────────────────────────
        cnf_f = section(body, '✅  Confirm Arrival')
        row2 = tk.Frame(cnf_f, bg=COLORS['panel'])
        row2.pack(pady=8)
        for loc in ['kitchen'] + TABLES:
            label = 'KITCHEN' if loc == 'kitchen' else loc.upper()
            styled_button(row2, label, COLORS['confirm'], COLORS['hover_cnf'],
                          lambda l=loc: self._on_confirm(l)).pack(
                          side='left', padx=4)

        # ── 3. SKIP TABLE ─────────────────────────────────────────────────────
        skp_f = section(body, '⏭️  Skip Table')
        row3 = tk.Frame(skp_f, bg=COLORS['panel'])
        row3.pack(pady=8)
        for t in TABLES:
            styled_button(row3, f'Skip {t.upper()}', COLORS['skip'],
                          COLORS['hover_skp'],
                          lambda tbl=t: self._on_skip(tbl)).pack(
                          side='left', padx=4)

        # ── 4. CANCEL ─────────────────────────────────────────────────────────
        cnl_f = section(body, '🛑  Cancel')
        row4 = tk.Frame(cnl_f, bg=COLORS['panel'])
        row4.pack(pady=8)
        styled_button(row4, '⛔  CANCEL RUN', COLORS['cancel'],
                      COLORS['hover_cnl'],
                      self._on_cancel, width=18).pack(padx=4)

        # ── 5. Status log ─────────────────────────────────────────────────────
        log_f = section(body, '📟  Activity Log')
        self.log = tk.Text(log_f, height=6, width=52,
                           bg='#0d1117', fg='#a5d6a7',
                           font=('Courier', 9), state='disabled',
                           relief='flat', bd=0)
        self.log.pack(padx=6, pady=6)

        # Footer
        tk.Label(root, text='GoAt Robotics Assessment — Butler Robot v1.0',
                 font=('Helvetica', 8), bg=COLORS['bg'],
                 fg=COLORS['subtext']).pack(pady=(0, 6))

    # ── Action handlers ───────────────────────────────────────────────────────

    def _log(self, msg: str):
        self.log.config(state='normal')
        self.log.insert('end', f'▶  {msg}\n')
        self.log.see('end')
        self.log.config(state='disabled')

    def _on_order(self, tables: list[str]):
        self.node.send_order(tables)
        self._log(f'Order sent → {", ".join(tables)}')

    def _on_multi_order(self):
        tables = [t for t, v in self.checks.items() if v.get()]
        if not tables:
            messagebox.showwarning('No tables selected',
                                   'Check at least one table before sending.')
            return
        self.node.send_order(tables)
        self._log(f'Multi-order → {", ".join(tables)}')

    def _on_confirm(self, location: str):
        self._log(f'Calling /confirm for {location}...')
        client, future = self.node.call_confirm_async(location)
        if future is None:
            self._log(f'{location}: Service unavailable (robot not waiting?)')
            return
        import time
        start = time.monotonic()
        # Poll on the main thread — spin_once() (running every 10ms) resolves it
        self.root.after(50, lambda: self._poll_confirm(location, client, future, start))

    def _poll_confirm(self, location, client, future, start):
        import time
        if future.done():
            try:
                result = future.result()
                ok = result and result.confirmed
            except Exception:
                ok = False
            msg = 'Confirmed!' if ok else 'Not confirmed (robot not waiting?)'
            self._log(f'{location}: {msg}')
            return  # done — no more scheduling
        if time.monotonic() - start > 5.0:
            self._log(f'{location}: Timed out waiting for confirm (5 s)')
            return
        # Future not ready yet — check again in 50 ms
        self.root.after(50, lambda: self._poll_confirm(location, client, future, start))

    def _on_skip(self, table: str):
        self.node.send_skip(table)
        self._log(f'Skip sent -> {table}')

    def _on_cancel(self):
        self.node.send_cancel()
        self._log('CANCEL sent — robot returning home.')

    def ros_spin_loop(self):
        """Non-blocking ROS spin on the Tkinter main thread every 10 ms."""
        rclpy.spin_once(self.node, timeout_sec=0)
        self.root.after(10, self.ros_spin_loop)

    def _poll_status(self):
        """Pipe /butler_status messages into the Activity Log every 200 ms."""
        status = self.node.latest_status
        if status and status != self._last_status:
            self._log(f'[Robot] {status}')
            self._last_status = status
        self.root.after(200, self._poll_status)

    def run(self):
        self.root.mainloop()



# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────
def main():
    # Disable ROS signal handlers so they don't clash with Tkinter's
    # C-level signal management — the root cause of the segfault.
    # SignalHandlerOptions.NO is the correct Humble API equivalent of
    # install_signal_handlers=False.
    signal.signal(signal.SIGINT, signal.SIG_DFL)   # fallback: reset to OS default
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    ros_node = ButlerGUINode()

    try:
        gui = ButlerGUI(ros_node)
        gui.run()  # ros_spin_loop() runs inside via root.after()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            ros_node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
