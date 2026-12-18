#!/usr/bin/env python3
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Talk to cmeresearch_bringup's map_manager like the webapp does.

usage: map_manager_cmd.py save <name> [--navigate]
       map_manager_cmd.py wait-map <name> [--timeout 90]

save      sends {"id", "action": "save", "name", "navigate"} on
          /map_manager/command and waits for last_result with that id;
          exits 1 unless it is ok
wait-map  waits until map_manager reports map_id <name> (localization on
          that map, position restored after "save & navigate")
Prints the relevant status fields.
"""
import argparse
import json
import sys
import time

from common import sim_node, spin_until
import rclpy
from std_msgs.msg import String


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('action', choices=('save', 'wait-map'))
    parser.add_argument('name')
    parser.add_argument('--navigate', action='store_true')
    parser.add_argument('--timeout', type=float, default=90.0)
    args = parser.parse_args()

    node = sim_node('sim_test_map_manager')
    status = {}

    def on_status(msg: String) -> None:
        status.clear()
        status.update(json.loads(msg.data))

    node.create_subscription(String, '/map_manager/status', on_status, 10)
    pub = node.create_publisher(String, '/map_manager/command', 10)
    if not spin_until(node, lambda: bool(status), 30.0):
        print('map_manager: no status')
        return 1
    if args.action == 'save':
        cmd_id = f'sim-test-{int(time.time())}'
        command = {'id': cmd_id, 'action': 'save', 'name': args.name}
        if args.navigate:
            command['navigate'] = True
        spin_until(node, lambda: pub.get_subscription_count() > 0, 10.0)
        pub.publish(String(data=json.dumps(command)))

        def saved() -> bool:
            return (status.get('last_result') or {}).get('id') == cmd_id

        ok = spin_until(node, saved, args.timeout)
        result = status.get('last_result') if ok else 'timeout'
        print(f'map save {args.name}: {json.dumps(result)}')
        ok = ok and result.get('ok') is True
    else:
        ok = spin_until(node, lambda: status.get('map_id') == args.name, args.timeout)
        print('map_manager: ' + json.dumps({k: status.get(k) for k in (
            'mode', 'map_id', 'map_name', 'locating', 'map_available', 'last_result')}))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
