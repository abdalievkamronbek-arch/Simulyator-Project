"""
Packet builder/sender for the Guangzhou Leadergame SMC-X24 (IMAX) motion
controller. Same 50-byte 0x1301 "write absolute position" packet already
proven working in the platform's mbox_bridge.py, reused here as a tested
transport for the kinematics module.
"""
import socket
import struct

CONTROLLER_IP = "192.168.15.201"
CONTROLLER_PORT = 7408
LOCAL_PORT = 8410  # controller only accepts UDP from this source port

ACTUATOR_LEAD_MM = 5.0
PULSES_PER_REV = 10000
MAX_EXTENSION_MM = 200.0

HEADER = bytes([0x55, 0xAA, 0x00, 0x00, 0x13, 0x01, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF])
TRAILER = bytes([0x12, 0x34, 0x56, 0x78, 0xAB, 0xCD])


class ControllerLink:
    def __init__(self, dry_run=False):
        self.dry_run = dry_run
        self._seq = 0
        self._sock = None
        if not dry_run:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.bind(("0.0.0.0", LOCAL_PORT))

    def _mm_to_pulses(self, mm):
        mm = max(0.0, min(MAX_EXTENSION_MM, mm))
        return int(mm / ACTUATOR_LEAD_MM * PULSES_PER_REV)

    def build_packet(self, extensions_mm, time_ms=50):
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        serial = struct.pack(">I", self._seq)
        time_code = struct.pack(">I", time_ms)
        positions = b"".join(struct.pack(">i", self._mm_to_pulses(mm)) for mm in extensions_mm)
        return HEADER + serial + time_code + positions + TRAILER

    def send(self, extensions_mm, time_ms=50):
        packet = self.build_packet(extensions_mm, time_ms)
        if self.dry_run:
            rounded = [round(float(v), 1) for v in extensions_mm]
            print(f"[dry-run] {rounded} mm -> {packet.hex()}")
        else:
            self._sock.sendto(packet, (CONTROLLER_IP, CONTROLLER_PORT))

    def close(self):
        if self._sock:
            self._sock.close()
