"""Offline dual-path tests for real_estop_cli (service missing/timeout/pub fail/normal)."""
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from go2edu_sport_bridge.real_estop_cli import dispatch_dual_estop


def test_dual_estop_service_missing_and_timeout_with_stub_pub():
    rclpy.init()
    try:
        pub_calls = []

        def fake_ok_pub(_timeout):
            pub_calls.append(1003)
            return {'status': 'OK', 'ok': True, 'elapsed_ms': 1.0, 'detail': 'stub'}

        # 1) Service missing -> service FAILS within timeout, pub STILL executes -> exit 2
        res_missing = dispatch_dual_estop(
            service_name='/test_estop/stub_missing/estop',
            service_timeout_sec=0.25,
            pub_timeout_sec=0.30,
            pub_fn=fake_ok_pub,
        )
        assert res_missing['exit_code'] == 2
        assert not res_missing['software_estop']['ok']
        assert res_missing['hardware_stopmove']['ok']
        assert len(pub_calls) == 1

        # 2) Service hangs -> service hits TIMEOUT, pub STILL executes non-blocking -> exit 2
        hang_node = Node('fake_hang_srv_stub')

        def hang_cb(_req, resp):
            time.sleep(1.2)
            resp.success = True
            return resp

        hang_node.create_service(Trigger, '/test_estop/stub_hang/estop', hang_cb)
        ex = SingleThreadedExecutor()
        ex.add_node(hang_node)
        stop_ev = threading.Event()
        t = threading.Thread(
            target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev.is_set(), False)],
            daemon=True,
        )
        t.start()
        try:
            t0 = time.monotonic()
            res_hang = dispatch_dual_estop(
                service_name='/test_estop/stub_hang/estop',
                service_timeout_sec=0.25,
                pub_timeout_sec=0.30,
                pub_fn=fake_ok_pub,
            )
            dt = time.monotonic() - t0
        finally:
            stop_ev.set()
            t.join(timeout=1.5)
            ex.remove_node(hang_node)
            hang_node.destroy_node()

        assert res_hang['exit_code'] == 2
        assert res_hang['software_estop']['status'] == 'TIMEOUT'
        assert res_hang['hardware_stopmove']['ok']
        assert len(pub_calls) == 2
        assert dt < 1.0

        # 3) Both paths fail -> exit 1
        res_both_fail = dispatch_dual_estop(
            service_name='/test_estop/stub_missing2/estop',
            service_timeout_sec=0.20,
            pub_timeout_sec=0.20,
            pub_fn=lambda _t: {'status': 'FAIL', 'ok': False, 'elapsed_ms': 1.0, 'detail': 'err'},
        )
        assert res_both_fail['exit_code'] == 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_dual_estop_live_unitree_api_all_four_cases():
    unitree_msg = pytest.importorskip('unitree_api.msg')
    UnitreeRequest = unitree_msg.Request

    rclpy.init()
    try:
        # 1) Service missing -> hardware StopMove (1003) STILL received
        fake_sub_node = Node('fake_sport_sub_1')
        received_api_ids = []
        fake_sub_node.create_subscription(
            UnitreeRequest,
            '/test_estop/missing/sport_req',
            lambda m: received_api_ids.append(int(m.header.identity.api_id)),
            10,
        )
        ex = SingleThreadedExecutor()
        ex.add_node(fake_sub_node)
        stop_ev = threading.Event()
        t = threading.Thread(
            target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev.is_set(), False)],
            daemon=True,
        )
        t.start()
        try:
            res_missing = dispatch_dual_estop(
                service_name='/test_estop/missing/estop',
                sport_topic='/test_estop/missing/sport_req',
                service_timeout_sec=0.35,
                pub_timeout_sec=0.50,
            )
            time.sleep(0.05)
        finally:
            stop_ev.set()
            t.join(timeout=0.5)
            ex.remove_node(fake_sub_node)
            fake_sub_node.destroy_node()

        assert res_missing['exit_code'] == 2
        assert not res_missing['software_estop']['ok']
        assert res_missing['hardware_stopmove']['ok']
        assert 1003 in received_api_ids

        # 2) Service hanging -> separate subscriber node still receives StopMove immediately!
        hang_srv_node = Node('fake_hang_srv_node')
        hang_sub_node = Node('fake_hang_sport_sub_node')
        received_hang = []
        hang_sub_node.create_subscription(
            UnitreeRequest,
            '/test_estop/hang/sport_req',
            lambda m: received_hang.append(int(m.header.identity.api_id)),
            10,
        )

        def hang_cb(_req, resp):
            time.sleep(1.5)
            resp.success = True
            return resp

        hang_srv_node.create_service(Trigger, '/test_estop/hang/estop', hang_cb)
        ex2_srv = SingleThreadedExecutor()
        ex2_srv.add_node(hang_srv_node)
        ex2_sub = SingleThreadedExecutor()
        ex2_sub.add_node(hang_sub_node)
        stop_ev2 = threading.Event()
        t2_srv = threading.Thread(
            target=lambda: [ex2_srv.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev2.is_set(), False)],
            daemon=True,
        )
        t2_sub = threading.Thread(
            target=lambda: [ex2_sub.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev2.is_set(), False)],
            daemon=True,
        )
        t2_srv.start()
        t2_sub.start()
        try:
            t0 = time.monotonic()
            res_hang = dispatch_dual_estop(
                service_name='/test_estop/hang/estop',
                sport_topic='/test_estop/hang/sport_req',
                service_timeout_sec=0.35,
                pub_timeout_sec=0.50,
            )
            elapsed_hang = time.monotonic() - t0
            time.sleep(0.05)
        finally:
            stop_ev2.set()
            t2_sub.join(timeout=1.0)
            t2_srv.join(timeout=2.0)
            ex2_sub.remove_node(hang_sub_node)
            ex2_srv.remove_node(hang_srv_node)
            hang_sub_node.destroy_node()
            hang_srv_node.destroy_node()

        assert res_hang['exit_code'] == 2
        assert res_hang['software_estop']['status'] == 'TIMEOUT'
        assert res_hang['hardware_stopmove']['ok']
        assert 1003 in received_hang
        assert elapsed_hang < 1.2

        # 3) Publish failure -> software service STILL succeeds; 4) Normal -> both succeed (exit 0)
        ok_srv_node = Node('fake_ok_srv_node')
        srv_hits = []

        def ok_cb(_req, resp):
            srv_hits.append(True)
            resp.success = True
            resp.message = 'estop ok'
            return resp

        ok_srv_node.create_service(Trigger, '/test_estop/ok/estop', ok_cb)
        received_ok = []
        ok_srv_node.create_subscription(
            UnitreeRequest,
            '/test_estop/ok/sport_req',
            lambda m: received_ok.append(int(m.header.identity.api_id)),
            10,
        )
        ex3 = SingleThreadedExecutor()
        ex3.add_node(ok_srv_node)
        stop_ev3 = threading.Event()
        t3 = threading.Thread(
            target=lambda: [ex3.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev3.is_set(), False)],
            daemon=True,
        )
        t3.start()
        try:
            res_pub_fail = dispatch_dual_estop(
                service_name='/test_estop/ok/estop',
                sport_topic='/test_estop/ok/sport_req',
                service_timeout_sec=0.80,
                pub_timeout_sec=0.50,
                pub_fn=lambda _t: {'status': 'FAIL', 'ok': False, 'elapsed_ms': 1.0, 'detail': 'injected'},
            )
            assert res_pub_fail['exit_code'] == 2
            assert res_pub_fail['software_estop']['ok']
            assert not res_pub_fail['hardware_stopmove']['ok']
            assert len(srv_hits) == 1

            res_normal = dispatch_dual_estop(
                service_name='/test_estop/ok/estop',
                sport_topic='/test_estop/ok/sport_req',
                service_timeout_sec=0.80,
                pub_timeout_sec=0.50,
            )
            time.sleep(0.05)
        finally:
            stop_ev3.set()
            t3.join(timeout=0.5)
            ex3.remove_node(ok_srv_node)
            ok_srv_node.destroy_node()

        assert res_normal['exit_code'] == 0
        assert res_normal['software_estop']['ok']
        assert res_normal['hardware_stopmove']['ok']
        assert 1003 in received_ok
    finally:
        if rclpy.ok():
            rclpy.shutdown()
