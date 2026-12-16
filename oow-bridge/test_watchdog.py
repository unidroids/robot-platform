import os
import sys
import unittest

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from watchdog import OfficerWatchdog


class _DummyLogger:
    def __init__(self):
        self.events = []

    def log_event(self, client_id, event_type, value=""):
        self.events.append((client_id, event_type, value))


class TestOfficerWatchdog(unittest.TestCase):
    def setUp(self):
        self.logger = _DummyLogger()
        self.wd = OfficerWatchdog(
            self.logger,
            zmq_address="ipc:///tmp/test-robot-oow-wd",
            fallback_address="tcp://127.0.0.1:0",
        )
        self.wd.is_running = True

    def tearDown(self):
        self.wd.is_running = False
        try:
            self.wd.zmq_pub.close(linger=0)
            self.wd.zmq_context.term()
        except Exception:
            pass

    def test_single_stray_heartbeat_stays_off_and_two_within_window_activate(self):
        self.assertEqual(self.wd.get_status(now=100.0), "OFF")

        # 1) Jediný zatoulaný heartbeat nesmí OOW zapnout
        self.wd.update_heartbeat("Op1", now=100.0)
        self.assertEqual(self.wd.get_status(now=100.1), "OFF")

        # 2) Druhý heartbeat do 1.2 s (0.5 s po prvním -> 2 Hz) aktivuje OOW na ON
        self.wd.update_heartbeat("Op1", now=100.5)
        self.assertEqual(self.wd.get_status(now=100.6), "ON")

    def test_2s_timeout_and_hysteresis_after_outage(self):
        # Aktivace dvěma heartbeaty po 0.5 s
        self.wd.update_heartbeat("Op1", now=10.0)
        self.wd.update_heartbeat("Op1", now=10.5)
        self.assertEqual(self.wd.get_status(now=10.6), "ON")

        # Výpadek jednoho/dvou paketů (1.5 s < 2.0 s) nesmí OOW shodit
        self.assertEqual(self.wd.get_status(now=12.0), "ON")
        self.wd.update_heartbeat("Op1", now=12.1)
        self.assertEqual(self.wd.get_status(now=12.2), "ON")

        # Skutečný výpadek >= 2.0 s shodí na OFF
        self.assertEqual(self.wd.get_status(now=14.15), "OFF")

        # Jediný zatoulaný paket po výpadku musí zůstat OFF
        self.wd.update_heartbeat("Op1", now=15.0)
        self.assertEqual(self.wd.get_status(now=15.1), "OFF")

        # Až 2. po sobě jdoucí heartbeat do 1.2 s znovu zapne ON
        self.wd.update_heartbeat("Op1", now=15.5)
        self.assertEqual(self.wd.get_status(now=15.6), "ON")


if __name__ == "__main__":
    unittest.main()
