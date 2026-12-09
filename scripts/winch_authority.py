#!/usr/bin/env python3
"""One board ownership transaction over the existing authenticated SSH channel."""
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/drivers/tether_winch_control/src'))
sys.path.insert(0, str(ROOT/'tools/car_web'))
from tether_winch_control.ownership import Authority
from winch import WinchClient, resolve_winch_config


def main():
    req = json.load(sys.stdin)
    if not re.fullmatch('[a-f0-9]{64}', req['token']):
        raise ValueError('控制会话无效')
    host, port = resolve_winch_config(None, None, ROOT/'tools/car_web', legacy_defaults=False)
    if [host, port or 8080] != req['endpoint']:
        raise ValueError('电脑与板端的绞盘地址不同')
    device = WinchClient(host, port or 8080)
    result = Authority().command(req['action'], req['token'], req.get('revision'), req['endpoint'],
                                 before_yield=lambda: device.send_duty(0))
    print(json.dumps(result))


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(str(error))
