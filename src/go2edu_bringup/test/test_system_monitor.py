import importlib.util
import os


def _load_monitor():
    script_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'scripts', 'system_monitor.py')
    )
    spec = importlib.util.spec_from_file_location('system_monitor', script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_cpu_and_meminfo_parsing():
    mod = _load_monitor()
    s1 = mod.parse_proc_stat('cpu  1000 0 200 8800 0 0 0 0 0 0\n')
    s2 = mod.parse_proc_stat('cpu  1200 0 300 9500 0 0 0 0 0 0\n')
    assert s1 == (8800, 10000)
    assert s2 == (9500, 11000)
    pct = mod.compute_cpu_percent(s1, s2)
    assert pct == 30.0

    mem = mod.parse_meminfo('MemTotal:        8000000 kB\nMemAvailable:    6000000 kB\n')
    assert mem['used_pct'] == 25.0
    assert mem['total_mb'] > 7000.0


def test_topic_rate_tracker():
    mod = _load_monitor()
    tracker = mod.TopicRateTracker(window_sec=2.0)
    for t in (10.0, 10.1, 10.2, 10.3, 10.4):
        tracker.record(t, stamp_latency_ms=12.5)
    summary = tracker.summary(10.5)
    assert summary['count'] == 5
    assert summary['hz'] > 2.0
    assert summary['latency_ms'] == 12.5
    assert summary['age_sec'] == 0.1
