"""系统熵源回退路径的离线单元测试, 无需连接 STM32 开发板。

覆盖操作系统熵源字节读取、SystemEntropySource 字流变换、SystemRngClient 的
固件模式接口、DerivedRng 派生分布与命令行回退标注。确定性伪随机源仅用于
此处验证算法边界，生产路径不做任何伪随机回退。
"""

from __future__ import annotations

import contextlib
import io
import json
import unittest
from unittest import mock

from PythonLib import __main__ as cli
from PythonLib.client import Stm32RngClient, Stm32RngError
from PythonLib.distributions import DerivedRng
from PythonLib.entropy import SystemEntropySource
from PythonLib.protocol import build_frame, parse_rng_response
from PythonLib.system_client import SystemRngClient
from PythonLib.system_entropy import backend_name, system_random_bytes


class SystemEntropyTests(unittest.TestCase):
    """操作系统熵源与回退客户端测试。"""

    def test_system_random_bytes_length_and_uniqueness(self) -> None:
        first = system_random_bytes(32)
        second = system_random_bytes(32)
        self.assertEqual(len(first), 32)
        self.assertEqual(system_random_bytes(0), b"")
        self.assertNotEqual(first, second)
        self.assertTrue(any(b != 0 for b in first))
        self.assertTrue(backend_name())
        with self.assertRaises(ValueError):
            system_random_bytes(-1)

    def test_source_stream_and_uniform_bounds(self) -> None:
        source = SystemEntropySource()
        source.next_u32()
        self.assertEqual(len(source._buffer), 100)
        for _ in range(120):
            self.assertTrue(0 <= source.next_u32() <= 0xFFFF_FFFF)
        u = source.uniform_unit()
        u_open = source.uniform_unit_open()
        self.assertTrue(0.0 <= u < 1.0)
        self.assertTrue(0.0 < u_open < 1.0)
        self.assertEqual(source.uniform_below(1), 0)
        for n in (6, 100, 1 << 20):
            self.assertTrue(0 <= source.uniform_below(n) < n)
        self.assertEqual(len(source.fill_bytes(17)), 17)
        self.assertIsInstance(source.standard_normal(), float)
        self.assertGreater(source.standard_exponential(), 0.0)
        with self.assertRaises(ValueError):
            source.uniform_below(0)

    def test_client_firmware_modes(self) -> None:
        dev = SystemRngClient()
        self.assertFalse(dev.is_hardware)
        self.assertEqual(dev.source_tag, "system")
        self.assertEqual(len(dev.raw(10)), 10)
        self.assertEqual(len(dev.stream(120)), 120)
        self.assertEqual(len(dev.random_bytes(3)), 12)
        for value in dev.uniform_int(1, 6, 20):
            self.assertTrue(1 <= value <= 6)
        for value in dev.uniform_f32(0.0, 10.0, 10):
            self.assertTrue(0.0 <= value < 10.0)
        for value in dev.normal(0.0, 1.0, 10):
            self.assertIsInstance(value, float)
        for value in dev.exponential(2.0, 10):
            self.assertGreaterEqual(value, 0.0)
        for value in dev.bernoulli(0.5, 20):
            self.assertIn(value, (0, 1))
        with self.assertRaises(Stm32RngError):
            dev.status()
        with self.assertRaises(Stm32RngError):
            dev.dma_status()
        with self.assertRaises(ValueError):
            dev.uniform_int(5, 1)

    def test_derived_distributions_on_system_source(self) -> None:
        dev = SystemRngClient()
        rng = DerivedRng(dev)
        self.assertEqual(len(rng.poisson(5.0, 8)), 8)
        self.assertEqual(len(rng.binomial(20, 0.5, 5)), 5)
        self.assertEqual(len(rng.geometric(0.5, 5)), 5)
        self.assertEqual(len(rng.gamma(2.0, 1.0, 5)), 5)
        self.assertEqual(len(rng.beta(2.0, 3.0, 5)), 5)
        self.assertEqual(len(rng.chi_squared(4.0, 5)), 5)
        self.assertEqual(len(rng.lognormal(0.0, 1.0, 5)), 5)
        self.assertEqual(len(rng.weibull(2.0, 1.0, 5)), 5)
        self.assertEqual(len(rng.cauchy(0.0, 1.0, 5)), 5)
        self.assertEqual(len(rng.pareto(1.0, 2.0, 5)), 5)
        self.assertEqual(len(rng.discrete([1.0, 2.0, 3.0], 5)), 5)
        self.assertEqual(len(rng.shuffle(10, 2)), 2)
        self.assertEqual(len(rng.sample(10, 3, 2)), 2)
        self.assertEqual(len(rng.uuid4(2)), 2)
        self.assertEqual(len(rng.token(8, 2)), 2)
        with self.assertRaises(ValueError):
            rng.poisson(0.0)

    def test_cli_system_entropy_marks_source_and_rejects_board_only(self) -> None:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = cli.main(["--system-entropy", "-n", "3", "raw", "-f", "json", "-q"])
        self.assertEqual(code, 0)
        payload = json.loads(buf.getvalue().strip())
        self.assertEqual(payload["source"], "system")
        self.assertEqual(payload["count"], 3)
        self.assertEqual(len(payload["values"]), 3)
        with self.assertRaises(Stm32RngError):
            cli.main(["--system-entropy", "status"])

    def test_cli_no_fallback_requires_device(self) -> None:
        def no_device(_opts: dict[str, object]) -> tuple[object, str]:
            raise Stm32RngError("模拟未检测到 STM32")

        with mock.patch.object(cli, "_open_client", side_effect=no_device):
            with self.assertRaises(Stm32RngError):
                cli.main(["--no-fallback", "-t", "50", "raw"])

    def test_repl_reuses_source_and_handles_control(self) -> None:
        script = (
            "info\n"
            "raw -n 3 -f json\n"
            "set count 2\n"
            "set format json\n"
            "raw\n"
            "badcmd\n"
            "exit\n"
        )
        out = io.StringIO()
        err = io.StringIO()
        with (
            contextlib.redirect_stdout(out),
            contextlib.redirect_stderr(err),
            mock.patch("sys.stdin", io.StringIO(script)),
        ):
            code = cli.main(["repl", "--system-entropy"])
        self.assertEqual(code, 0)
        text = out.getvalue()
        self.assertIn("source=system", text)
        payloads = [
            json.loads(line[line.index("{"):])
            for line in text.splitlines()
            if '"mode"' in line and "{" in line
        ]
        self.assertEqual(len(payloads), 2)
        self.assertTrue(all(p["source"] == "system" for p in payloads))
        self.assertEqual([p["count"] for p in payloads], [3, 2])
        self.assertIn("错误: 未知命令: badcmd", err.getvalue())

    def test_hardware_client_source_tag(self):
        with mock.patch("PythonLib.client.SerialTransport") as transport:
            transport.return_value.is_open = True
            client = Stm32RngClient(port="COMx")
        self.assertTrue(client.is_hardware)
        self.assertEqual(client.source_tag, "stm32")

    def test_virtual_cdc_loopback_frames_and_seq(self):
        from PythonLib.protocol import Mode
        from test_usb_cdc_loopback import CdcLink, encode_request_payload

        link = CdcLink(None)
        first, _ = link.exchange(build_frame())
        self.assertEqual(parse_rng_response(first).seq, 0)
        second, _ = link.exchange(build_frame(encode_request_payload(Mode.RAW, 100)))
        resp = parse_rng_response(second)
        self.assertEqual(resp.seq, 1)
        self.assertEqual(resp.mode, int(Mode.RAW))
        self.assertEqual(resp.count, 100)
        self.assertEqual(len(resp.values), 100)

    def test_virtual_cdc_backpressure_rejects_whole_frames(self):
        from PythonLib.protocol import Mode
        from test_usb_cdc_loopback import CdcLink, encode_request_payload

        link = CdcLink(None)
        requests = [build_frame(encode_request_payload(Mode.RAW, 100)) for _ in range(12)]
        ok, bad = link.burst(requests)
        self.assertEqual((ok, bad), (4, 0))
        self.assertEqual(link.device.rejected, 8)
        self.assertEqual(link.device.tx_dropped, 8 * 426)


if __name__ == "__main__":
    unittest.main()
