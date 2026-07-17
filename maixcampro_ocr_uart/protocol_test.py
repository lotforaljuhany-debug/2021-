"""Desktop unit tests for serial_protocol.py; no MaixCAM hardware required."""

import struct
import unittest

from serial_protocol import SerialProtocol


def payload(values=(8, 973, 160, 112)):
    return struct.pack("<iiii", *values)


class SerialProtocolTests(unittest.TestCase):
    def make_parser(self):
        return SerialProtocol(expected_payload_length=16, max_payload_length=16)

    def test_encode_and_parse_normal_frame(self):
        protocol = self.make_parser()
        raw_payload = payload()
        frame = protocol.encode(raw_payload)
        self.assertEqual(frame[0], 0xAA)
        self.assertEqual(frame[1:3], b"\x10\x00")
        self.assertEqual(frame[-1], 0x55)
        self.assertEqual(protocol.feed(frame), [raw_payload])

    def test_byte_by_byte_fragmentation(self):
        protocol = self.make_parser()
        raw_payload = payload((1, 800, 10, 20))
        decoded = []
        for byte in protocol.encode(raw_payload):
            decoded.extend(protocol.feed(bytes((byte,))))
        self.assertEqual(decoded, [raw_payload])

    def test_multiple_sticky_frames(self):
        protocol = self.make_parser()
        first = payload((2, 901, 30, 40))
        second = payload((3, 902, 50, 60))
        stream = protocol.encode(first) + protocol.encode(second)
        self.assertEqual(protocol.feed(stream), [first, second])

    def test_leading_noise_is_discarded(self):
        protocol = self.make_parser()
        raw_payload = payload()
        self.assertEqual(
            protocol.feed(b"boot log\r\n" + protocol.encode(raw_payload)),
            [raw_payload],
        )
        self.assertEqual(protocol.discarded_bytes, 10)

    def test_bad_length_recovers_to_next_frame(self):
        protocol = self.make_parser()
        raw_payload = payload()
        bad = bytes((0xAA, 0x0F, 0x00, 0x00, 0x55))
        self.assertEqual(protocol.feed(bad + protocol.encode(raw_payload)), [raw_payload])
        self.assertGreaterEqual(protocol.bad_length_frames, 1)

    def test_bad_checksum_recovers_to_next_frame(self):
        protocol = self.make_parser()
        raw_payload = payload()
        bad = bytearray(protocol.encode(raw_payload))
        bad[-2] ^= 0x01
        self.assertEqual(
            protocol.feed(bytes(bad) + protocol.encode(raw_payload)),
            [raw_payload],
        )
        self.assertEqual(protocol.bad_checksum_frames, 1)

    def test_bad_tail_recovers_to_next_frame(self):
        protocol = self.make_parser()
        raw_payload = payload()
        bad = bytearray(protocol.encode(raw_payload))
        bad[-1] = 0x54
        self.assertEqual(
            protocol.feed(bytes(bad) + protocol.encode(raw_payload)),
            [raw_payload],
        )
        self.assertEqual(protocol.bad_tail_frames, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)

