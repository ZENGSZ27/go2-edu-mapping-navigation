#!/usr/bin/env python3
"""Non-blocking dual-path emergency stop dispatcher for Go2 EDU.

Concurrently invokes /go2edu/safety/estop (Trigger) and publishes StopMove (API 1003)
to /api/sport/request so failure or hang of either path never blocks the other.
Exit codes:
  0: Both software E-stop service and hardware StopMove publish succeeded.
  2: Partial success (exactly one path succeeded; both attempted within timeout).
  1: Both paths failed.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import sys
import time
from typing import Any, Callable, Dict, Optional

from go2edu_sport_bridge.sport_interface import (
    UnitreeSportClientSpec,
    assert_high_level_only,
)


def _run_service_path(
    node: Any,
    service_name: str,
    timeout_sec: float,
    service_fn: Optional[Callable[[float], Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    if service_fn is not None:
        return service_fn(timeout_sec)

    from std_srvs.srv import Trigger

    cli = node.create_client(Trigger, service_name)
    try:
        wait_slice = min(timeout_sec * 0.6, max(0.1, timeout_sec - 0.1))
        if not cli.wait_for_service(timeout_sec=wait_slice):
            return {
                'status': 'MISSING',
                'ok': False,
                'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
                'detail': f'Service {service_name} unavailable within {wait_slice:.2f}s',
            }

        rem = max(0.05, timeout_sec - (time.monotonic() - t0))
        fut = cli.call_async(Trigger.Request())
        deadline = time.monotonic() + rem
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)

        if not fut.done():
            return {
                'status': 'TIMEOUT',
                'ok': False,
                'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
                'detail': f'Service {service_name} call timed out after {timeout_sec:.2f}s',
            }

        resp = fut.result()
        ok = bool(resp is not None and getattr(resp, 'success', False))
        return {
            'status': 'OK' if ok else 'REJECTED',
            'ok': ok,
            'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
            'detail': getattr(resp, 'message', '') if resp is not None else 'empty response',
        }
    except Exception as exc:
        return {
            'status': 'FAIL',
            'ok': False,
            'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
            'detail': f'{type(exc).__name__}: {exc}',
        }
    finally:
        try:
            node.destroy_client(cli)
        except Exception:
            pass


def _run_sport_pub_path(
    node: Any,
    topic_name: str,
    timeout_sec: float,
    repeat_count: int = 3,
    pub_fn: Optional[Callable[[float], Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    if pub_fn is not None:
        return pub_fn(timeout_sec)

    try:
        assert_high_level_only(topic_name)
        from unitree_api.msg import Request as UnitreeRequest

        pub = node.create_publisher(UnitreeRequest, topic_name, 10)
        try:
            # Brief bounded DDS discovery grace so an active subscriber receives StopMove cleanly.
            disc_deadline = min(time.monotonic() + min(0.25, timeout_sec * 0.4), time.monotonic() + timeout_sec)
            while pub.get_subscription_count() == 0 and time.monotonic() < disc_deadline:
                time.sleep(0.01)

            stop_payload = UnitreeSportClientSpec.build_stop_payload()
            sent = 0
            for idx in range(max(1, repeat_count)):
                if (time.monotonic() - t0) >= timeout_sec:
                    break
                msg = UnitreeRequest()
                msg.header.identity.id = int(time.monotonic_ns() & 0xFFFFFFFF) + idx
                msg.header.identity.api_id = int(stop_payload['api_id'])
                msg.parameter = str(stop_payload['parameter'])
                pub.publish(msg)
                sent += 1
                if idx + 1 < repeat_count:
                    time.sleep(0.02)

            if sent == 0:
                return {
                    'status': 'TIMEOUT',
                    'ok': False,
                    'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
                    'detail': f'Timed out before publishing StopMove on {topic_name}',
                }
            return {
                'status': 'OK',
                'ok': True,
                'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
                'detail': f'Published {sent}x StopMove(1003) on {topic_name} (subs={pub.get_subscription_count()})',
            }
        finally:
            try:
                node.destroy_publisher(pub)
            except Exception:
                pass
    except Exception as exc:
        return {
            'status': 'FAIL',
            'ok': False,
            'elapsed_ms': round((time.monotonic() - t0) * 1000.0, 2),
            'detail': f'{type(exc).__name__}: {exc}',
        }


def dispatch_dual_estop(
    service_name: str = '/go2edu/safety/estop',
    sport_topic: str = UnitreeSportClientSpec.SPORT_REQUEST_TOPIC,
    service_timeout_sec: float = 1.5,
    pub_timeout_sec: float = 1.5,
    repeat_count: int = 3,
    service_fn: Optional[Callable[[float], Dict[str, Any]]] = None,
    pub_fn: Optional[Callable[[float], Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """Execute software E-stop service call and hardware StopMove publish independently."""
    import threading
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    own_init = not rclpy.ok()
    if own_init:
        rclpy.init()

    node = Node('go2edu_real_estop_dispatcher')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop_spin = threading.Event()

    def _spin():
        while not stop_spin.is_set() and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.02)
            except Exception:
                break

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            f_srv = pool.submit(_run_service_path, node, service_name, service_timeout_sec, service_fn)
            f_pub = pool.submit(_run_sport_pub_path, node, sport_topic, pub_timeout_sec, repeat_count, pub_fn)
            sw_res = f_srv.result(timeout=service_timeout_sec + 1.0)
            hw_res = f_pub.result(timeout=pub_timeout_sec + 1.0)
    finally:
        stop_spin.set()
        spin_thread.join(timeout=0.5)
        try:
            executor.remove_node(node)
            node.destroy_node()
        except Exception:
            pass
        if own_init and rclpy.ok():
            rclpy.shutdown()

    sw_ok = bool(sw_res.get('ok', False))
    hw_ok = bool(hw_res.get('ok', False))
    if sw_ok and hw_ok:
        exit_code = 0
    elif sw_ok or hw_ok:
        exit_code = 2
    else:
        exit_code = 1

    return {
        'exit_code': exit_code,
        'software_estop': sw_res,
        'hardware_stopmove': hw_res,
    }


def parse_args(argv: Optional[list] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description='Dispatch Go2 EDU dual-path E-stop.')
    p.add_argument('--service', default='/go2edu/safety/estop')
    p.add_argument('--sport-topic', default=UnitreeSportClientSpec.SPORT_REQUEST_TOPIC)
    p.add_argument('--service-timeout', type=float, default=1.5)
    p.add_argument('--pub-timeout', type=float, default=1.5)
    p.add_argument('--repeat', type=int, default=3)
    p.add_argument('--json-out', default='')
    return p.parse_args(argv)


def main(argv: Optional[list] = None) -> int:
    args = parse_args(argv)
    report = dispatch_dual_estop(
        service_name=args.service,
        sport_topic=args.sport_topic,
        service_timeout_sec=args.service_timeout,
        pub_timeout_sec=args.pub_timeout,
        repeat_count=args.repeat,
    )
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2))
    return int(report['exit_code'])


if __name__ == '__main__':
    raise SystemExit(main())
