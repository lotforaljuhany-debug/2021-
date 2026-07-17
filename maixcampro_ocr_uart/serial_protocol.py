"""Streaming encoder/decoder for the MaixCAM <-> MSPM0 UART protocol."""

import struct


class SerialProtocol:
    """Parse framed bytes while tolerating noise, partial frames and sticky packets."""

    HEAD = 0xAA
    TAIL = 0x55

    def __init__(self, expected_payload_length=None, max_payload_length=256):
        self.expected_payload_length = expected_payload_length
        self.max_payload_length = max_payload_length
        self._buffer = bytearray()
        self.valid_frames = 0
        self.bad_length_frames = 0
        self.bad_checksum_frames = 0
        self.bad_tail_frames = 0
        self.discarded_bytes = 0

    @staticmethod
    def _checksum(data):
        return sum(data) & 0xFF

    def encode(self, payload):
        payload = bytes(payload)
        if len(payload) > 0xFFFF:
            raise ValueError("payload is too large")

        length_bytes = struct.pack("<H", len(payload))
        checksum = self._checksum(length_bytes + payload)
        return bytes((self.HEAD,)) + length_bytes + payload + bytes(
            (checksum, self.TAIL)
        )

    def feed(self, data):
        """Feed arbitrary bytes and return every complete valid payload found."""
        if data:
            self._buffer.extend(data)

        payloads = []
        while True:
            header_index = self._buffer.find(bytes((self.HEAD,)))
            if header_index < 0:
                self.discarded_bytes += len(self._buffer)
                self._buffer.clear()
                break
            if header_index > 0:
                self.discarded_bytes += header_index
                del self._buffer[:header_index]

            if len(self._buffer) < 3:
                break

            payload_length = self._buffer[1] | (self._buffer[2] << 8)
            if (payload_length > self.max_payload_length or
                    (self.expected_payload_length is not None and
                     payload_length != self.expected_payload_length)):
                self.bad_length_frames += 1
                del self._buffer[0]
                continue

            frame_length = payload_length + 5
            if len(self._buffer) < frame_length:
                break

            checksum_index = 3 + payload_length
            tail_index = checksum_index + 1
            if self._buffer[tail_index] != self.TAIL:
                self.bad_tail_frames += 1
                del self._buffer[0]
                continue

            expected_checksum = self._checksum(
                self._buffer[1:checksum_index]
            )
            if self._buffer[checksum_index] != expected_checksum:
                self.bad_checksum_frames += 1
                del self._buffer[0]
                continue

            payloads.append(bytes(self._buffer[3:checksum_index]))
            del self._buffer[:frame_length]
            self.valid_frames += 1

        return payloads

    def reset(self):
        self._buffer.clear()

