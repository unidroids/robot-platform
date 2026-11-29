import json
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from handlers.odm_handler import OdmHandler  # noqa: E402


class TestOdmHandler(unittest.TestCase):
    def test_handle_includes_host_mono_ns_and_preserves_fields(self) -> None:
        mock_pub = MagicMock()
        mock_ctx = MagicMock()
        mock_ctx.socket.return_value = mock_pub

        with patch("handlers.odm_handler.zmq.Context.instance", return_value=mock_ctx):
            handler = OdmHandler()
            handler.handle(b"$ODM123456,-10,456789,120,-130*CS\r\n")

        self.assertEqual(handler.get_latest(), b"123456,-10,456789,120,-130")
        mock_pub.send_multipart.assert_called_once()
        topic, raw_payload = mock_pub.send_multipart.call_args[0][0]
        self.assertEqual(topic, b"ODM")

        payload = json.loads(raw_payload.decode("utf-8"))
        self.assertEqual(payload["ts"], 123456)
        self.assertEqual(payload["left_steps"], -10)
        self.assertEqual(payload["right_steps"], 456789)
        self.assertEqual(payload["left_speed"], 120)
        self.assertEqual(payload["right_speed"], -130)
        self.assertIsInstance(payload["host_mono_ns"], int)
        self.assertGreater(payload["host_mono_ns"], 0)


if __name__ == "__main__":
    unittest.main()
