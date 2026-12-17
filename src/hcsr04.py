"""HC-SR04 초음파 센서. TRIG는 물리 핀 29번, 분압한 ECHO는 31번에 연결한다."""

import fcntl
import math
import os
import select
import struct
import time
from contextlib import ExitStack

TRIG = 5
ECHO = 6
TRIGGER_NS = 15_000
SOUND_SPEED_CM_S = 34_300
MIN_CM, MAX_CM = 2.0, 400.0
MIN_INTERVAL_NS = 75_000_000
RISE_TIMEOUT_NS = 6_000_000
ECHO_TIMEOUT_NS = 68_000_000

# Linux GPIO v1 인터페이스 (linux/gpio.h)
INPUT, OUTPUT, PULL_DOWN = 1, 2, 1 << 6
RISING, FALLING = 1, 2
LOW = bytes(64)
HIGH = bytes([1]) + bytes(63)


def in_range(cm):
    return cm is not None and MIN_CM <= cm <= MAX_CM


def _gpio_ioctl(fd, command, buffer):
    request = (3 << 30) | (len(buffer) << 16) | (0xB4 << 8) | command
    return fcntl.ioctl(fd, request, buffer)


def _request_line(chip, command, layout, *fields):
    buffer = bytearray(struct.pack(layout, *fields))
    _gpio_ioctl(chip, command, buffer)
    return struct.unpack_from("=i", buffer, len(buffer) - 4)[0]


class HCSR04:
    """커널에 기록된 ECHO의 상승·하강 시각으로 왕복 시간을 구한다."""

    def __enter__(self):
        with ExitStack() as stack:
            chip = os.open("/dev/gpiochip0", os.O_RDONLY)
            stack.callback(os.close, chip)
            self.echo_fd = _request_line(
                chip, 0x04, "=III32si", ECHO, INPUT | PULL_DOWN, RISING | FALLING, b"hcsr04-echo", 0
            )
            stack.callback(os.close, self.echo_fd)
            # TRIG 한 핀만 출력으로 열고 초기값은 LOW로 둔다.
            self.trig_fd = _request_line(
                chip, 0x03, "=I252xI64x32sIi", TRIG, OUTPUT, b"hcsr04-trig", 1, 0
            )
            stack.callback(os.close, self.trig_fd)
            idle = struct.pack("=I64x16x", INPUT | PULL_DOWN)
            stack.callback(_gpio_ioctl, self.trig_fd, 0x0A, idle)
            self.next_trigger_ns = time.monotonic_ns() + MIN_INTERVAL_NS
            self.resources = stack.pop_all()
        return self

    def __exit__(self, *exc):
        self.resources.close()

    def read_distance(self):
        """거리(cm)를 반환한다. 범위 초과는 inf, 신호 누락은 None이다."""
        self.last_pulse_ms = None
        wait_ns = self.next_trigger_ns - time.monotonic_ns()
        if wait_ns > 0:
            time.sleep(wait_ns / 1e9)

        # 이전 측정에서 남은 이벤트를 비운다. 잡음이 계속되면 이번 측정은 건너뛴다.
        for _ in range(16):
            if not select.select([self.echo_fd], [], [], 0)[0]:
                break
            os.read(self.echo_fd, 16)
        else:
            return None
        level = bytearray(64)
        _gpio_ioctl(self.echo_fd, 0x08, level)
        if level[0]:
            return None

        started_ns = time.monotonic_ns()
        self.next_trigger_ns = started_ns + MIN_INTERVAL_NS
        try:
            _gpio_ioctl(self.trig_fd, 0x09, HIGH)
            pulse_end_ns = time.monotonic_ns() + TRIGGER_NS
            while time.monotonic_ns() < pulse_end_ns:
                pass
        finally:
            _gpio_ioctl(self.trig_fd, 0x09, LOW)

        edge_times = []
        for expected_edge, timeout_ns in ((RISING, RISE_TIMEOUT_NS), (FALLING, ECHO_TIMEOUT_NS)):
            deadline_ns = started_ns + timeout_ns
            # 프로세스가 깨어난 시각과 실제 핀 상태가 바뀐 시각은 다를 수 있다.
            wait_s = max(0, deadline_ns - time.monotonic_ns()) / 1e9
            if not select.select([self.echo_fd], [], [], wait_s)[0]:
                return None
            stamp_ns, edge = struct.unpack_from("=QI", os.read(self.echo_fd, 16))
            if edge != expected_edge or not started_ns <= stamp_ns <= deadline_ns:
                return None
            edge_times.append(stamp_ns)
        if time.monotonic_ns() > deadline_ns:
            return None
        width_ns = edge_times[1] - edge_times[0]
        if width_ns <= 0:
            return None
        self.last_pulse_ms = width_ns / 1e6
        cm = width_ns * (SOUND_SPEED_CM_S / 2e9)  # 왕복 거리의 절반
        return cm if cm <= MAX_CM else math.inf
