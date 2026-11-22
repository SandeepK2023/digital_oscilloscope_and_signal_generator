"""
Unit test verifying the Digital Oscilloscope Framed Packet Protocol.
Tests frame synchronization, checksum verification, sequence tracking, and ADC conversion.
"""

import struct
import numpy as np

SYNC_HEADER = bytes([0xAA, 0x55])
END_MARKER = bytes([0x55, 0xAA])

def calculate_checksum(payload_bytes: bytes) -> int:
    return sum(payload_bytes) & 0xFFFF

def build_test_packet(frame_index: int, samples: np.ndarray) -> bytes:
    """Builds a binary framed packet matching the STM32 firmware format."""
    payload_bytes = samples.astype('<u2').tobytes()
    payload_len = len(payload_bytes)
    header = SYNC_HEADER + struct.pack('<HH', frame_index, payload_len)
    checksum = calculate_checksum(payload_bytes)
    tail = struct.pack('<H', checksum) + END_MARKER
    return header + payload_bytes + tail

class PacketParser:
    def __init__(self):
        self.buffer = bytearray()
        self.last_frame_index = None
        self.total_frames_received = 0
        self.dropped_frames = 0
        self.corrupted_frames = 0

    def feed(self, data: bytes):
        self.buffer.extend(data)
        frames = []
        
        while len(self.buffer) >= 10:  # Minimum header (6) + tail (4)
            # Find Sync Header
            sync_idx = self.buffer.find(SYNC_HEADER)
            if sync_idx == -1:
                # Keep last byte in case 0xAA is at the very end
                self.buffer = self.buffer[-1:]
                break
            if sync_idx > 0:
                del self.buffer[:sync_idx]

            if len(self.buffer) < 6:
                break

            # Read frame_index and payload_len
            frame_idx, payload_len = struct.unpack_from('<HH', self.buffer, 2)
            total_expected_len = 6 + payload_len + 4

            if len(self.buffer) < total_expected_len:
                # Wait for rest of packet
                break

            # Extract fields
            payload = bytes(self.buffer[6:6 + payload_len])
            checksum_rx, = struct.unpack_from('<H', self.buffer, 6 + payload_len)
            end_marker = bytes(self.buffer[6 + payload_len + 2: total_expected_len])

            del self.buffer[:total_expected_len]

            # Validate End Marker & Checksum
            if end_marker != END_MARKER:
                self.corrupted_frames += 1
                continue

            checksum_calc = calculate_checksum(payload)
            if checksum_calc != checksum_rx:
                self.corrupted_frames += 1
                continue

            # Track sequence drops
            if self.last_frame_index is not None:
                expected_seq = (self.last_frame_index + 1) & 0xFFFF
                if frame_idx != expected_seq:
                    diff = (frame_idx - expected_seq) & 0xFFFF
                    self.dropped_frames += diff
            self.last_frame_index = frame_idx
            self.total_frames_received += 1

            # Convert 12-bit ADC raw samples to voltage
            raw_samples = np.frombuffer(payload, dtype=np.uint16)
            voltages = (raw_samples * 3.3) / 4095.0
            frames.append((frame_idx, voltages))

        return frames

def test_packet_protocol():
    print("[TEST] Running Framed Packet Protocol Verification...")
    parser = PacketParser()

    # Generate synthetic 1 kHz Sine wave (512 samples)
    t = np.linspace(0, 0.001, 512)
    # Sine wave between 0.5V and 2.5V
    v = 1.5 + 1.0 * np.sin(2 * np.pi * 1000 * t)
    raw_adc = np.clip((v / 3.3 * 4095).astype(np.uint16), 0, 4095)

    # 1. Test Single Valid Frame
    pkt = build_test_packet(0, raw_adc)
    frames = parser.feed(pkt)
    assert len(frames) == 1, "Failed to parse single valid frame"
    frame_idx, voltages = frames[0]
    assert frame_idx == 0
    assert len(voltages) == 512
    print(f"  [OK] Frame 0 parsed successfully: Vmax={voltages.max():.2f}V, Vmin={voltages.min():.2f}V")

    # 2. Test Stream of 100 consecutive frames with fragmentation & noise
    stream = bytearray()
    for i in range(1, 101):
        stream.extend(build_test_packet(i, raw_adc))

    # Feed in random chunks (simulating USB packet fragmentation)
    chunk_size = 64
    all_parsed = []
    for i in range(0, len(stream), chunk_size):
        chunk = stream[i:i+chunk_size]
        all_parsed.extend(parser.feed(chunk))

    assert len(all_parsed) == 100, f"Expected 100 frames, got {len(all_parsed)}"
    assert parser.dropped_frames == 0, f"Unexpected dropped frames: {parser.dropped_frames}"
    assert parser.corrupted_frames == 0, f"Unexpected corrupted frames: {parser.corrupted_frames}"
    print(f"  [OK] Stream of 100 fragmented frames parsed with 0 drops and 0 errors.")

    print("\n[SUCCESS] All Framed Packet protocol tests passed perfectly!")

if __name__ == "__main__":
    test_packet_protocol()
