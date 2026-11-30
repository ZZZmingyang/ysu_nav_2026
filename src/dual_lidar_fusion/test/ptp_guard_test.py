"""Unit tests for the PTP health gate's wire parser and verification expiry."""
import importlib.util
import json
from pathlib import Path
import socket
import struct
import tempfile
import unittest


path = Path(__file__).resolve().parents[1] / 'tools' / 'mid360_ptp_guard.py'
spec = importlib.util.spec_from_file_location('mid360_ptp_guard', path)
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)


class PtpGuardTest(unittest.TestCase):
    def test_parse_livox_packet(self):
        frame = bytearray(78)
        frame[12:14] = b'\x08\x00'
        frame[14] = 0x45
        frame[23] = socket.IPPROTO_UDP
        frame[26:30] = socket.inet_aton('192.168.1.107')
        struct.pack_into('!HHHH', frame, 34, 56300, 56301, 1388, 0)
        struct.pack_into('<H', frame, 43, 1380)
        frame[53] = 1
        struct.pack_into('<Q', frame, 70, 1_700_000_000_000_000_000)
        self.assertEqual(guard.extract_packet(frame),
                         (('192.168.1.107', 56301), 1, 1_700_000_000_000_000_000))
        self.assertIsNone(guard.extract_packet(frame[:-1]))
        frame[20] = 0x20  # More fragments
        self.assertIsNone(guard.extract_packet(frame))

    def test_master_response_requires_master_state(self):
        self.assertIsNotNone(guard.MASTER.search('portState MASTER\n'))
        self.assertIsNone(guard.MASTER.search('portState LISTENING\n'))
        self.assertIsNone(guard.MASTER.search('portState SLAVE\n'))

    def test_verification_gate_expires(self):
        with tempfile.TemporaryDirectory() as temp:
            state = Path(temp) / 'state.json'
            self.assertFalse(guard.fresh_verification(state, 10.))
            state.write_text(json.dumps({'verified': True, 'master': True, 'monotonic': 10.}))
            self.assertTrue(guard.fresh_verification(state, 10.2))
            self.assertFalse(guard.fresh_verification(state, 10.4))
            self.assertFalse(guard.fresh_verification(state, 9.9))
            state.write_text(json.dumps({'verified': True, 'master': False, 'monotonic': 10.}))
            self.assertFalse(guard.fresh_verification(state, 10.2))


if __name__ == '__main__':
    unittest.main()
