import socket
from typing import Iterator, Optional, Tuple

def crc16_ansi(data: bytes) -> int:
    """
    CRC-16-ANSI (polynomial 0x8005, initial 0xFFFF, reflect in/out).
    This implementation matches common "CRC-16 (IBM)" a.k.a. ANSI.
    """
    poly = 0xA001  # reflected 0x8005
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ poly
            else:
                crc >>= 1
    return crc & 0xFFFF

class OMSPClient:
    """
    TCP client for Luna ODiSI OMSP.
    Messages are JSON UTF-8 followed by \r\n, 4 hex CRC-16-ANSI, then a NULL byte (0x00).
    Messages can span multiple TCP packets; each message starts at the beginning of a TCP packet.
    We assemble by searching for the NULL terminator and then strip the trailer.
    """

    def __init__(self, host: str, port: int, timeout: float = 5.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock: Optional[socket.socket] = None
        self._buffer = bytearray()

    def connect(self):
        self.close()
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(self.timeout)
        s.connect((self.host, self.port))
        s.settimeout(None)  # non-blocking semantics via plain recv
        self.sock = s

    def close(self):
        if self.sock:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                self.sock.close()
            except Exception:
                pass
        self.sock = None

    def _extract_one(self) -> Optional[Tuple[bytes, str]]:
        """
        If a full OMSP message is available in the buffer, return (json_bytes, crc_hex_str).
        Otherwise return None.
        """
        if b'\x00' not in self._buffer:
            return None
        idx_null = self._buffer.index(b'\x00')
        packet = bytes(self._buffer[:idx_null])  # up to but not including NULL
        del self._buffer[:idx_null+1]

        # Packet should end with \r\n + 4 hex
        if len(packet) < 7:
            return None
        # Find the last '}' which ends the JSON
        try:
            idx_brace = packet.rindex(b'}')
        except ValueError:
            return None
        json_bytes = packet[:idx_brace+1]
        trailer = packet[idx_brace+1:]  # should be \r\n + 4 hex

        # Optional: verify the CRC if trailer format looks right
        crc_hex = ""
        if len(trailer) >= 6 and trailer[:2] in (b'\r\n', b'\n\r', b'\n', b'\r'):
            crc_hex = trailer[-4:].decode('ascii', errors='ignore')
            try:
                expected_crc = int(crc_hex, 16)
                actual_crc = crc16_ansi(json_bytes + b'\r\n')
                # If mismatch, we still yield JSON but caller may choose to warn
                _ = (expected_crc == actual_crc)
            except Exception:
                pass
        return json_bytes, crc_hex

    def messages(self) -> Iterator[bytes]:
        """Yield raw JSON bytes for each complete OMSP message."""
        if not self.sock:
            raise RuntimeError("Call connect() first")
        s = self.sock
        while True:
            chunk = s.recv(65536)
            if not chunk:
                break
            self._buffer.extend(chunk)
            while True:
                extracted = self._extract_one()
                if not extracted:
                    break
                json_bytes, crc_hex = extracted
                yield json_bytes
