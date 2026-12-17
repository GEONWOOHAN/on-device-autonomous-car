"""주행 프로그램과 거리 모니터가 같은 센서 값을 공유한다."""

import fcntl
import json
import math
import os
import stat
import time
import uuid
from contextlib import contextmanager
from pathlib import Path


def runtime_dir():
    uid = os.getuid()
    base = Path("/run/user") / str(uid)
    if not base.is_dir():
        base = Path("/dev/shm")

    directory = base / f"raspi-2wd-{uid}"
    directory.mkdir(mode=0o700, exist_ok=True)
    info = directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != uid or info.st_mode & 0o077:
        raise OSError("주행 상태 폴더의 소유자와 접근 권한을 확인하세요.")
    return directory


@contextmanager
def hardware_lock(directory, timeout=0):
    """모터와 센서를 한 프로그램에서만 제어하도록 잠근다."""
    with (directory / "hardware.lock").open("a+b") as lock:
        deadline = time.monotonic() + timeout
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.04)
        yield


class DriveTelemetry:
    def __init__(self, directory, session_id):
        self.directory = directory
        self.session_id = session_id
        self.last_cm = None

    def publish(self, seq, cm, obstacle, phase):
        if cm is not None and math.isfinite(cm):
            self.last_cm = cm
        distance = "far" if cm == math.inf else cm
        sample = [self.session_id, seq, distance, self.last_cm, int(obstacle), phase]

        # 모니터가 쓰다 만 값을 읽지 않도록 한 번에 교체한다.
        temp = self.directory / "latest.tmp"
        temp.write_text(json.dumps(sample, allow_nan=False), encoding="ascii")
        temp.replace(self.directory / "latest")


def claim_hardware(stack):
    directory = runtime_dir()
    # 모니터에 먼저 사용 요청을 알리고 센서를 반납할 때까지 기다린다.
    request = stack.enter_context((directory / "intent").open("a+b", buffering=0))
    fcntl.flock(request, fcntl.LOCK_EX | fcntl.LOCK_NB)
    session_id = uuid.uuid4().hex
    request.truncate(0)
    request.write(session_id.encode("ascii"))
    telemetry = DriveTelemetry(directory, session_id)
    telemetry.publish(0, None, False, "stopped")
    stack.enter_context(hardware_lock(directory, timeout=2))
    return telemetry


def driver_active(request):
    try:
        fcntl.flock(request, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except BlockingIOError:
        return True
    fcntl.flock(request, fcntl.LOCK_UN)
    return False


def read_sample(directory, request):
    try:
        data = json.loads((directory / "latest").read_text(encoding="ascii"))
    except FileNotFoundError:
        return None

    session_id, seq, distance, last_cm, obstacle, phase = data
    if session_id.encode("ascii") != os.pread(request.fileno(), 32, 0):
        return None
    cm = math.inf if distance == "far" else distance
    return seq, cm, last_cm, obstacle, phase
