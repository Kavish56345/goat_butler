#!/usr/bin/env python3
"""
butler_cli.py
GoAt Butler Robot — Terminal CLI Control Panel

A pure-terminal replacement for the Tkinter GUI.
Works in any environment — no display server, no X11, no EGL required.

ROS2 Interfaces:
  Publish:
    /order   goat_butler_interfaces/msg/Order  — new orders
    /skip    std_msgs/msg/String               — skip a table
    /cancel  std_msgs/msg/Empty                — cancel current run
  Service:
    /confirm goat_butler_interfaces/srv/Confirm — confirm robot arrival
  Subscribe:
    /butler_status std_msgs/msg/String          — live robot state

Usage:
  ros2 run goat_butler_logic butler_cli
"""

import threading
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Empty
from goat_butler_interfaces.msg import Order
from goat_butler_interfaces.srv import Confirm

TABLES = ['table1', 'table2', 'table3']

# ANSI colours (degrade gracefully if terminal doesn't support them)
GRN  = '\033[92m'
YLW  = '\033[93m'
RED  = '\033[91m'
BLU  = '\033[94m'
CYN  = '\033[96m'
BOLD = '\033[1m'
RST  = '\033[0m'


def info(msg: str):  print(f'{GRN}  ✔  {msg}{RST}')
def warn(msg: str):  print(f'{YLW}  ⚠  {msg}{RST}')
def err(msg: str):   print(f'{RED}  ✘  {msg}{RST}')
def status(msg: str):print(f'{CYN}  🤖  {msg}{RST}')
def hr():            print(f'{BLU}{"─" * 44}{RST}')


# ─────────────────────────────────────────────────────────────────────────────
# ROS2 Node
# ─────────────────────────────────────────────────────────────────────────────
class ButlerCLINode(Node):
    def __init__(self):
        super().__init__('butler_cli')
        self.order_pub  = self.create_publisher(Order,  '/order',  10)
        self.skip_pub   = self.create_publisher(String, '/skip',   10)
        self.cancel_pub = self.create_publisher(Empty,  '/cancel', 10)

        self.create_subscription(
            String, '/butler_status',
            lambda msg: status(msg.data),
            10)

        self.get_logger().info('Butler CLI node started.')

    # ── Publishers ────────────────────────────────────────────────────────────

    def send_order(self, table_ids: list):
        msg = Order()
        msg.table_ids = table_ids
        msg.status    = 'new'
        self.order_pub.publish(msg)
        info(f'Order sent → {", ".join(table_ids)}')

    def send_skip(self, table: str):
        msg = String()
        msg.data = table
        self.skip_pub.publish(msg)
        info(f'Skip sent → {table}')

    def send_cancel(self):
        self.cancel_pub.publish(Empty())
        warn('CANCEL sent — robot returning home.')

    # ── Service call (blocking but runs on menu thread, safe here) ────────────

    def call_confirm(self, location: str) -> bool:
        import time
        client = self.create_client(Confirm, '/confirm')
        print(f'  Waiting for /confirm service...')
        if not client.wait_for_service(timeout_sec=3.0):
            err(f'/confirm not available (robot not at {location}?)')
            return False
        req = Confirm.Request()
        req.location_id = location
        future = client.call_async(req)
        # spin_until_future_complete is safe here — spin thread is separate
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        try:
            result = future.result()
            if result and result.confirmed:
                info(f'Confirmed at {location}!')
                return True
        except Exception as exc:
            err(f'Service exception: {exc}')
        warn(f'Not confirmed at {location} (robot not waiting?).')
        return False


# ─────────────────────────────────────────────────────────────────────────────
# Menu helpers
# ─────────────────────────────────────────────────────────────────────────────

def prompt_tables() -> list:
    """Ask user to pick one or more tables by number."""
    print()
    for i, t in enumerate(TABLES, 1):
        print(f'    {BOLD}{i}{RST}. {t}')
    print(f'    {BOLD}a{RST}. All tables')
    raw = input('  Select table(s) [e.g. 1  or  1,2  or  a]: ').strip().lower()
    if raw == 'a':
        return TABLES[:]
    selected = []
    for part in raw.replace(' ', ',').split(','):
        part = part.strip()
        if part.isdigit():
            idx = int(part) - 1
            if 0 <= idx < len(TABLES):
                selected.append(TABLES[idx])
    return selected


def prompt_location() -> str:
    """Ask user to pick a location to confirm."""
    locs = ['kitchen'] + TABLES
    print()
    for i, loc in enumerate(locs, 1):
        print(f'    {BOLD}{i}{RST}. {loc}')
    raw = input('  Select location: ').strip()
    if raw.isdigit():
        idx = int(raw) - 1
        if 0 <= idx < len(locs):
            return locs[idx]
    warn('Invalid choice.')
    return ''


def prompt_skip_table() -> str:
    """Ask user which table to skip."""
    print()
    for i, t in enumerate(TABLES, 1):
        print(f'    {BOLD}{i}{RST}. {t}')
    raw = input('  Select table to skip: ').strip()
    if raw.isdigit():
        idx = int(raw) - 1
        if 0 <= idx < len(TABLES):
            return TABLES[idx]
    warn('Invalid choice.')
    return ''


# ─────────────────────────────────────────────────────────────────────────────
# Main menu loop (runs on the main thread)
# ─────────────────────────────────────────────────────────────────────────────

def menu_loop(node: ButlerCLINode):
    while rclpy.ok():
        print()
        hr()
        print(f'{BOLD}{BLU}  GoAt Butler — Terminal Control Panel{RST}')
        hr()
        print(f'  {BOLD}1{RST}. Send order')
        print(f'  {BOLD}2{RST}. Confirm arrival')
        print(f'  {BOLD}3{RST}. Skip table')
        print(f'  {BOLD}4{RST}. Cancel run')
        print(f'  {BOLD}q{RST}. Quit')
        hr()

        try:
            choice = input('  > ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if choice == '1':
            tables = prompt_tables()
            if tables:
                node.send_order(tables)
            else:
                warn('No valid table selected.')

        elif choice == '2':
            loc = prompt_location()
            if loc:
                node.call_confirm(loc)

        elif choice == '3':
            table = prompt_skip_table()
            if table:
                node.send_skip(table)

        elif choice == '4':
            confirm = input('  Confirm cancel? [y/N]: ').strip().lower()
            if confirm == 'y':
                node.send_cancel()

        elif choice == 'q':
            print('  Exiting CLI...')
            break

        else:
            warn('Unknown option.')


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node = ButlerCLINode()

    # Spin the node in a background thread so subscribers stay live
    # while the main thread runs the blocking input() menu loop.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        menu_loop(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
