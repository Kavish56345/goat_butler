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
import threading
import rclpy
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
        self.get_logger().info('Butler GUI node started.')

    def send_order(self, table_ids: list[str]):
        msg = Order()
        msg.table_ids = table_ids
        msg.status    = 'new'
        self.order_pub.publish(msg)
        self.get_logger().info(f'Order sent → {table_ids}')

    def send_skip(self, table: str):
        msg = String()
        msg.data = table
        self.skip_pub.publish(msg)
        self.get_logger().info(f'Skip sent → {table}')

    def send_cancel(self):
        self.cancel_pub.publish(Empty())
        self.get_logger().info('Cancel sent.')

    def call_confirm(self, location: str) -> bool:
        """Async service call — runs in a daemon thread (NOT in the executor).

        We must NOT call spin_until_future_complete here because the
        MultiThreadedExecutor is already spinning on this node in main().
        Instead we use call_async() and poll future.done() with a sleep
        loop — the executor processes the response in the background.
        """
        import time
        client = self.create_client(Confirm, '/confirm')
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(
                f'/confirm service not available (robot not waiting at {location}?)')
            return False
        req = Confirm.Request()
        req.location_id = location
        future = client.call_async(req)

        # Poll — executor (running in main thread pool) will fill the future
        timeout = 5.0
        start   = time.monotonic()
        while not future.done():
            if time.monotonic() - start > timeout:
                self.get_logger().warn(f'Confirm at {location} timed out (5 s).')
                return False
            time.sleep(0.05)

        try:
            result = future.result()
            if result and result.confirmed:
                self.get_logger().info(f'Confirmed at {location}!')
                return True
        except Exception as exc:
            self.get_logger().error(f'Service call exception: {exc}')
        self.get_logger().warn(f'Confirm at {location} rejected or timed out.')
        return False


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
        # Run in thread to avoid blocking tkinter
        threading.Thread(target=self._confirm_thread, args=(location,),
                         daemon=True).start()

    def _confirm_thread(self, location: str):
        ok = self.node.call_confirm(location)
        result = '✅ Confirmed!' if ok else '❌ Not confirmed (robot not waiting?)'
        self.root.after(0, lambda: self._log(f'{location}: {result}'))

    def _on_skip(self, table: str):
        self.node.send_skip(table)
        self._log(f'Skip sent → {table}')

    def _on_cancel(self):
        self.node.send_cancel()
        self._log('⛔ CANCEL sent — robot returning home.')

    def run(self):
        self.root.mainloop()


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    ros_node = ButlerGUINode()

    # MultiThreadedExecutor lets the service response callback and topic
    # publishers run concurrently without crashing each other.
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(ros_node)

    spin_thread = threading.Thread(
        target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        gui = ButlerGUI(ros_node)
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
