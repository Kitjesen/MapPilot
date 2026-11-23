"""Tests for graceful shutdown and port latency metrics."""

from __future__ import annotations

import time
import unittest

from runtime.module import Module
from runtime.stream import In, Out


# ── Graceful shutdown with timeout ───────────────────────────────────────────

class _HangingModule(Module, layer=0):
    out: Out[int]

    def stop(self):
        time.sleep(30)  # hang forever (in test context)
        super().stop()


class TestGracefulShutdown(unittest.TestCase):

    def test_hung_module_does_not_block_shutdown(self):
        from runtime.host import HostBuilder
        bp = HostBuilder()
        bp.add(_HangingModule, name="Hang")
        system = bp.build()
        system.start()

        t0 = time.time()
        system.stop(timeout_per_module=0.5)
        elapsed = time.time() - t0

        self.assertLess(elapsed, 3.0,
                        f"Shutdown took {elapsed:.1f}s — should have timed out at 0.5s")


# ── In port latency percentiles ──────────────────────────────────────────────

class TestPortLatencyPercentiles(unittest.TestCase):

    def test_empty_returns_empty_dict(self):
        port = In(int, "test")
        self.assertEqual(port.latency_percentiles(), {})

    def test_records_after_deliver(self):
        port = In(int, "test")
        values = []
        port.subscribe(lambda x: values.append(x))

        for i in range(10):
            port._deliver(i)

        pct = port.latency_percentiles()
        self.assertIn("p50_ms", pct)
        self.assertIn("p95_ms", pct)
        self.assertIn("p99_ms", pct)
        self.assertIn("max_ms", pct)
        self.assertEqual(pct["samples"], 10)

    def test_circular_buffer_wraps(self):
        port = In(int, "test")
        port.subscribe(lambda x: None)

        # Deliver more than window size
        for i in range(300):
            port._deliver(i)

        pct = port.latency_percentiles()
        self.assertEqual(pct["samples"], In._LATENCY_WINDOW)

    def test_latency_in_port_summary(self):
        """port_summary() includes latency percentiles."""

        class _M(Module, layer=0):
            data: In[int]
            out: Out[int]

        m = _M()
        m.setup()
        m.data.subscribe(lambda x: None)
        m.data._deliver(42)

        summary = m.port_summary()
        self.assertIn("latency", summary["ports_in"]["data"])
        self.assertIn("p50_ms", summary["ports_in"]["data"]["latency"])


if __name__ == "__main__":
    unittest.main()
