#!/usr/bin/env python3
"""
audio_bridge.py: ROS2 node that receives raw UDP 8-channel u32 (24-bit effective)
audio from STM32, extracts all 8 channels to mono 16-bit each, aggregates into
20ms RTP L16 packets, and forwards to 8 separate UDP ports for GStreamer audiomixer.

A background thread sends silence RTP packets when no MCU data is received,
ensuring LiveKit always detects the audio track.

Launch: ros2 run robot_ctrl audio_bridge.py
        ros2 run robot_ctrl audio_bridge.py --ros-args -p recv_port:=3000 -p send_base_port:=5005
"""

import socket
import struct
import time
import threading

import rclpy
from rclpy.node import Node

NUM_CHANNELS = 8
FRAME_SIZE = NUM_CHANNELS * 4
SAMPLE_RATE = 44100
PTIME_MS = 20
SAMPLES_PER_RTP = SAMPLE_RATE * PTIME_MS // 1000
SILENCE_PAYLOAD = b'\x00\x00' * SAMPLES_PER_RTP


def extract_channel_s16(data: bytes, channel: int) -> list:
    """Extract one channel from interleaved u32le data, return signed 16-bit sample list."""
    num_frames = len(data) // FRAME_SIZE
    samples = []
    for i in range(num_frames):
        offset = i * FRAME_SIZE + channel * 4
        raw = struct.unpack_from("<I", data, offset)[0]
        sample24 = raw & 0xFFFFFF
        if sample24 & 0x800000:
            sample24 -= 0x1000000
        samples.append(max(-32768, min(32767, sample24)))
    return samples


def build_rtp_l16(samples: list, seq: int, timestamp: int, ssrc: int) -> bytes:
    """Pack int16 sample list into an RTP L16 packet (big-endian payload)."""
    hdr = struct.pack(">BBHII", 0x80, 96, seq & 0xFFFF,
                      timestamp & 0xFFFFFFFF, ssrc)
    payload = struct.pack(f">{len(samples)}h", *samples)
    return hdr + payload


class AudioBridgeNode(Node):
    def __init__(self):
        super().__init__('audio_bridge_node')

        self.declare_parameter('recv_port', 3000)
        self.declare_parameter('send_base_port', 5005)

        self._recv_port = self.get_parameter('recv_port').value
        self._send_base_port = self.get_parameter('send_base_port').value
        self._running = True

        self.get_logger().info(
            f"recv=0.0.0.0:{self._recv_port} "
            f"send=127.0.0.1:{self._send_base_port}~{self._send_base_port + NUM_CHANNELS - 1} "
            f"channels={NUM_CHANNELS} sample_rate={SAMPLE_RATE} ptime={PTIME_MS}ms "
            f"samples_per_rtp={SAMPLES_PER_RTP}")

        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._recv_sock.bind(("0.0.0.0", self._recv_port))
        self._recv_sock.settimeout(0.5)

        self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._send_addrs = [("127.0.0.1", self._send_base_port + ch) for ch in range(NUM_CHANNELS)]

        self._has_data_event = threading.Event()

        self._silence_thread = threading.Thread(target=self._silence_sender, daemon=True)
        self._silence_thread.start()

        self._worker_thread = threading.Thread(target=self._udp_loop, daemon=True)
        self._worker_thread.start()

    def _silence_sender(self):
        """Background thread: send silence RTP packets when no MCU data arrives."""
        seqs = [0] * NUM_CHANNELS
        timestamp = 0
        ssrc_base = 0x41554430

        while self._running:
            if self._has_data_event.wait(timeout=PTIME_MS / 1000.0):
                self._has_data_event.clear()
                continue

            for ch in range(NUM_CHANNELS):
                hdr = struct.pack(">BBHII", 0x80, 96, seqs[ch] & 0xFFFF,
                                  timestamp & 0xFFFFFFFF, ssrc_base + ch)
                self._send_sock.sendto(hdr + SILENCE_PAYLOAD, self._send_addrs[ch])
                seqs[ch] += 1
            timestamp += SAMPLES_PER_RTP

    def _udp_loop(self):
        """Main UDP receive and RTP forward loop."""
        seqs = [0] * NUM_CHANNELS
        timestamp = 0
        ssrc_base = 0x41554430
        sample_bufs = [[] for _ in range(NUM_CHANNELS)]

        pkt_count = 0
        rtp_count = 0
        last_log_time = time.monotonic()
        start_time = None
        total_frames = 0

        while self._running:
            try:
                data, addr = self._recv_sock.recvfrom(65536)
            except socket.timeout:
                now = time.monotonic()
                if now - last_log_time > 5.0:
                    self.get_logger().info(f"[idle] no data on port {self._recv_port}")
                    last_log_time = now
                continue

            self._has_data_event.set()

            pkt_count += 1
            pkt_len = len(data)
            num_frames = pkt_len // FRAME_SIZE
            if num_frames == 0:
                continue

            if start_time is None:
                start_time = time.monotonic()
                self.get_logger().info(
                    f"[first] from {addr[0]}:{addr[1]}, size={pkt_len}B, frames={num_frames}")

            total_frames += num_frames

            for ch in range(NUM_CHANNELS):
                samples = extract_channel_s16(data, ch)
                sample_bufs[ch].extend(samples)

            while len(sample_bufs[0]) >= SAMPLES_PER_RTP:
                for ch in range(NUM_CHANNELS):
                    chunk = sample_bufs[ch][:SAMPLES_PER_RTP]
                    sample_bufs[ch] = sample_bufs[ch][SAMPLES_PER_RTP:]

                    pkt = build_rtp_l16(chunk, seqs[ch], timestamp, ssrc_base + ch)
                    self._send_sock.sendto(pkt, self._send_addrs[ch])
                    seqs[ch] += 1

                timestamp += SAMPLES_PER_RTP
                rtp_count += NUM_CHANNELS

            now = time.monotonic()
            if now - last_log_time >= 10.0:
                elapsed = now - start_time
                measured_rate = total_frames / elapsed if elapsed > 0 else 0
                self.get_logger().info(
                    f"[stats] udp_recv={pkt_count}, rtp_sent={rtp_count} ({NUM_CHANNELS}ch), "
                    f"sample_rate={measured_rate:.0f}Hz, buf={len(sample_bufs[0])}samples")
                last_log_time = now

        self._recv_sock.close()
        self._send_sock.close()
        self.get_logger().info(f"stopped. udp_recv={pkt_count}, rtp_sent={rtp_count}")

    def destroy_node(self):
        self._running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AudioBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
