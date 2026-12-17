"""실시간 거리 표시, 측정 주기 비교, LED와 부저 시험."""

import argparse
import math
import signal
import sys
import time
from collections import deque
from contextlib import ExitStack
from statistics import median

from control_panel import BEEP_DURATION, BUZZER_HZ, BUZZER_PIN, RED_PIN
from drive_telemetry import claim_hardware, driver_active, hardware_lock, read_sample, runtime_dir
from drive_until_obstacle import SAMPLE_PERIOD, STOP_CM, obstacle_detected
from hcsr04 import HCSR04, MIN_CM, in_range

PHASE_NAMES = {
    "forward": "직진",
    "stopped": "정지",
    "reverse": "후진",
    "right": "우회전",
    "done": "종료",
    "idle": "대기",
}


def distance_text(cm):
    if cm is None:
        return "신호 누락"
    if math.isinf(cm):
        return "미감지"
    return f"{cm:.1f} cm" if cm >= MIN_CM else "2 cm 미만"


def display(seq, cm, last_cm, obstacle, phase, median_cm=None):
    current = f"#{seq:05d}  현재 {distance_text(cm)}"
    status = PHASE_NAMES[phase]
    if not sys.stdout.isatty():
        # PC에서 읽는 출력은 측정마다 한 줄씩 보낸다.
        last = "--" if last_cm is None else distance_text(last_cm)
        print(
            f"{current}  |  최근 거리 {last}  |  {STOP_CM:g}cm 이하 {int(obstacle)}/1  |  {status}",
            flush=True,
        )
        return

    if phase == "idle":
        center = "--" if median_cm is None else distance_text(median_cm)
        if obstacle:
            status = "장애물 감지"
        elif not in_range(cm):
            status = "거리 확인 불가"
        current += f" | 3회 중앙값 {center}"
    print(f"\r{current} | {status}\033[K", end="", flush=True)


def measure_idle(request, period):
    last_cm = None
    count = 0
    recent = deque(maxlen=3)
    with HCSR04() as sensor:
        while not driver_active(request):
            start = time.monotonic()
            cm = sensor.read_distance()
            count += 1
            if in_range(cm):
                last_cm = cm
                if recent and obstacle_detected(recent[-1]) != obstacle_detected(cm):
                    recent.clear()
                recent.append(cm)
            else:
                recent.clear()
            center = median(recent) if len(recent) == 3 else None
            display(count, cm, last_cm, obstacle_detected(cm), "idle", center)
            time.sleep(max(0, start + period - time.monotonic()))


def monitor(period):
    print("초음파 거리 측정 | Ctrl+C로 종료", flush=True)
    print("미감지 = 측정 범위 초과 | 신호 누락 = 유효한 펄스 없음", flush=True)
    directory = runtime_dir()
    with (directory / "intent").open("a+b") as request:
        while True:
            # 주행 중에는 초음파를 따로 쏘지 않고 주행 프로그램의 값을 표시한다.
            previous = None
            while driver_active(request):
                sample = read_sample(directory, request)
                if sample is not None and sample != previous:
                    display(*sample)
                    previous = sample
                time.sleep(SAMPLE_PERIOD / 2)
            try:
                with hardware_lock(directory):
                    if not driver_active(request):
                        measure_idle(request, period)
            except BlockingIOError:
                time.sleep(SAMPLE_PERIOD)


def check_red_led(stack, factory):
    from gpiozero import DigitalOutputDevice

    red = stack.enter_context(
        DigitalOutputDevice(RED_PIN, initial_value=False, pin_factory=factory)
    )
    stack.callback(red.off)
    print("빨간 LED 점멸 시험", flush=True)
    for i in range(3):
        print(f"  {i + 1}/3", flush=True)
        red.on()
        time.sleep(0.8)
        red.off()
        time.sleep(0.5)


def setup_alert_test(stack):
    from gpiozero import PWMOutputDevice
    from gpiozero.pins.rpigpio import RPiGPIOFactory

    factory = RPiGPIOFactory()
    stack.callback(factory.close)
    check_red_led(stack, factory)
    buzzer = stack.enter_context(
        PWMOutputDevice(BUZZER_PIN, frequency=BUZZER_HZ, initial_value=0, pin_factory=factory)
    )
    stack.callback(buzzer.off)
    return buzzer


def compare(sensor, telemetry, target, buzzer=None):
    # 두 번째 측정은 순서를 거꾸로 진행한다.
    if buzzer is None:
        plan = [(80, False), (120, False)]
        count = 25
    else:
        plan = [(80, False), (120, True), (80, True), (120, False)]
        count = 24

    groups = {condition: [] for condition in plan}
    print(f"표적 거리 {target:g}cm | 측정 중에는 차량을 움직이지 마세요.", flush=True)
    seq = 0
    last_ping = time.monotonic()
    for block, (ms, sound) in enumerate(plan + plan[::-1], 1):
        mode = "시험음" if sound else "무음"
        print(f"{block}/{2 * len(plan)}  {ms}ms  {mode}", flush=True)
        for i in range(count):
            time.sleep(max(0, last_ping + ms / 1000 - time.monotonic()))
            last_ping = time.monotonic()
            # 측정값에 관계없이 480ms마다 시험음을 낸다.
            beep = sound and i * ms % 480 == 0
            if beep:
                buzzer.value = 0.5
            try:
                cm = sensor.read_distance()
                groups[ms, sound].append((cm, sensor.last_pulse_ms))
                seq += 1
                telemetry.publish(seq, cm, obstacle_detected(cm), "idle")
                if beep:
                    time.sleep(max(0, last_ping + BEEP_DURATION - time.monotonic()))
            finally:
                if beep:
                    buzzer.off()
    return groups


def print_results(groups, target):
    for (ms, sound), rows in sorted(groups.items()):
        valid = [cm for cm, _ in rows if in_range(cm)]
        over_range = [pulse for cm, pulse in rows if cm == math.inf]
        missing = sum(cm is None for cm, _ in rows)
        short = len(rows) - len(valid) - len(over_range) - missing
        hits = sum(abs(cm - target) <= 3 for cm in valid)
        near = sum(obstacle_detected(cm) for cm, _ in rows)
        center = distance_text(median(valid)) if valid else "--"
        pulse = f" ({median(over_range):.1f}ms)" if over_range else ""
        mode = "시험음" if sound else "무음"
        print(
            f"{ms}ms {mode} | {target:g}±3cm {hits}/{len(rows)} ({hits / len(rows):.0%}) | "
            f"유효 {len(valid)} | 중앙값 {center} | {STOP_CM:g}cm 이하 {near}회 | "
            f"미감지 {len(over_range)}{pulse} | 신호 누락 {missing} | 2cm 미만 {short}"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--target", type=float, help="고정 표적 거리(cm), 80ms와 120ms 비교")
    mode.add_argument(
        "--period", type=int, choices=(80, 120), default=80, help="실시간 측정 간격(ms)"
    )
    mode.add_argument(
        "--check-alerts", action="store_true", help="빨간 LED 시험 후 30cm에서 부저 영향 비교"
    )
    args = parser.parse_args()
    if args.target is not None and not in_range(args.target):
        parser.error("표적 거리는 2~400cm 범위로 지정하세요.")
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)

    if args.target is None and not args.check_alerts:
        monitor(args.period / 1000)
        return

    target = 30 if args.check_alerts else args.target
    with ExitStack() as stack:
        telemetry = claim_hardware(stack)
        buzzer = setup_alert_test(stack) if args.check_alerts else None
        sensor = stack.enter_context(HCSR04())
        groups = compare(sensor, telemetry, target, buzzer)
    print_results(groups, target)


if __name__ == "__main__":
    try:
        main()
    except BlockingIOError:
        raise SystemExit("모터 또는 센서가 사용 중입니다.")
    except KeyboardInterrupt:
        print("\n측정 종료")
