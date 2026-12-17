"""초음파 센서로 장애물을 감지하고 두 바퀴를 제어한다.

시연 실행
    python3 -B -u drive_until_obstacle.py --demo --run --period 120 --seconds 60

버튼을 눌렀다 떼면 출발하고 다시 누르면 정지한다. 대기 시간도 60초에 포함된다.
시연 중에는 장애물이 20cm 이내에 있으면 횟수 제한 없이 회피한다.
--run을 생략하면 모터를 구동하지 않고 주행 판단만 확인할 수 있다.
"""

import argparse
import math
import signal
import time
from contextlib import ExitStack

from control_panel import ControlPanel
from drive_telemetry import claim_hardware
from hcsr04 import HCSR04, MIN_CM, in_range
from motors import Motors, stop_on_signal

STOP_CM = 50.0
RESUME_CM = 55.0
CLEAR_SAMPLES = 3
TURN_LIMIT_CM = 10
SAMPLE_PERIOD = 0.080
MAX_RUN_SECONDS = 60

STOP_PAUSE = 0.20
DIRECTION_PAUSE = 0.04
REVERSE_SECONDS = 0.50
TURN_SECONDS = 0.80
STANDARD_AVOIDANCE_LIMIT = 2  # 일반 주행에서만 적용한다.
MAX_DUTY = 0.40


def obstacle_detected(cm):
    return cm is not None and 0 < cm <= STOP_CM


def forward_duty(cm):
    if not in_range(cm) or cm <= STOP_CM:
        return 0.0
    if cm <= 70:
        return 0.30
    if cm <= 100:
        return 0.35
    return MAX_DUTY


class DriveController:
    def __init__(self, motors, avoid):
        self.motors = motors
        self.avoid = avoid
        self.obstacle_stops = 0
        self.reversals = 0
        self.turns = 0
        self.phase = "stopped"
        self.reset()

    @property
    def motion(self):
        if self.phase in ("forward", "reverse", "right"):
            return self.phase
        return "stopped"

    def reset(self):
        if self.motors is not None and self.motion != "stopped":
            self.motors.stop()
        self.phase = "stopped"
        self.clear_count = 0
        self.confirm_count = 0
        self.ready_at = 0.0
        self.stop_at = None

    def move(self, direction, duty):
        if self.motors is not None:
            self.motors.drive(direction, duty)
        self.phase = direction

    def check_timeout(self, now):
        if self.stop_at is None or now < self.stop_at:
            return
        finished_reverse = self.phase == "reverse"
        self.reset()
        if finished_reverse:
            self.phase = "before_turn"
        self.ready_at = now + DIRECTION_PAUSE

    def check_obstacle(self, now, near, clear):
        # 정지 후 두 번 더 측정한다. 둘 중 한 번은 가까운 물체가 감지돼야 한다.
        if self.phase == "confirm":
            self.confirm_count += 1
            if near:
                self.phase = "confirmed"
                return
            if self.confirm_count < 2 and not clear:
                return
        elif near:
            # 정지 대기 시간이 끝나도 장애물이 남아 있는지 다시 확인한다.
            if now >= self.ready_at:
                self.move("reverse", MAX_DUTY)
                self.reversals += 1
                self.stop_at = now + REVERSE_SECONDS
            return
        self.reset()
        self.clear_count = int(clear)

    def update(self, cm, now):
        self.check_timeout(now)
        valid = in_range(cm)
        near = valid and obstacle_detected(cm)
        clear = valid and cm > RESUME_CM

        if self.phase == "forward":
            if valid and not near:
                self.move("forward", forward_duty(cm))
                return
            self.reset()
            if near:
                self.obstacle_stops += 1
                if self.avoid and self.reversals < STANDARD_AVOIDANCE_LIMIT:
                    self.phase = "confirm"
                    self.ready_at = now + STOP_PAUSE
            return

        if self.phase in ("confirm", "confirmed"):
            self.check_obstacle(now, near, clear)
            return

        if not valid:
            self.reset()
            return
        if self.phase in ("reverse", "right"):
            if self.phase == "right" and cm < TURN_LIMIT_CM:
                self.reset()
            return
        if now < self.ready_at:
            return
        if self.phase == "before_turn":
            if cm < TURN_LIMIT_CM:
                self.reset()
            else:
                self.move("right", MAX_DUTY)
                self.turns += 1
                self.stop_at = now + TURN_SECONDS
            return

        # 경계 부근의 오차로 출발과 정지가 반복되지 않도록 여유를 둔다.
        self.clear_count = self.clear_count + 1 if clear else 0
        if self.clear_count >= CLEAR_SAMPLES:
            self.move("forward", forward_duty(cm))


class DemoDriver(DriveController):
    """전진 중이나 회전 직후 장애물이 가까우면 후진과 우회전을 반복한다."""

    def __init__(self, motors, stop_cm):
        super().__init__(motors, avoid=True)
        self.stop_cm = stop_cm
        self.blocked = False
        self.starts = 0
        self.avoidance_active = False

    def begin_avoidance(self, now):
        if self.phase == "forward":
            self.obstacle_stops += 1
        self.reset()
        self.blocked = True
        self.avoidance_active = True
        self.phase = "before_reverse"
        self.ready_at = now + STOP_PAUSE

    def update(self, cm, now):
        self.check_timeout(now)
        over = cm == math.inf
        if not over and not in_range(cm):
            self.reset()
            return

        near = not over and cm <= self.stop_cm
        # 회피 중 신호가 끊겨 멈춘 경우, 가까운 거리값이 다시 들어와야 재시도한다.
        retry = self.avoidance_active and self.phase == "stopped"
        if near and (self.phase in ("forward", "after_turn") or retry):
            self.begin_avoidance(now)
            return
        if self.phase == "forward":
            self.move("forward", demo_duty(cm))
            return

        # 회피 중에는 전방 센서의 방향이 바뀐다. 거리 판단은 회전이 끝나고 재개한다.
        if self.phase == "before_reverse":
            if now >= self.ready_at:
                self.move("reverse", MAX_DUTY)
                self.reversals += 1
                self.stop_at = now + REVERSE_SECONDS
            return
        if self.phase in ("reverse", "right"):
            return
        if self.phase == "before_turn":
            if now >= self.ready_at:
                self.move("right", MAX_DUTY)
                self.turns += 1
                self.stop_at = now + TURN_SECONDS
            return

        if near:
            self.blocked = True
        if now < self.ready_at:
            return
        # 장애물을 감지한 상태라면 범위 초과만으로 다시 출발하지 않는다.
        clear = not over and cm > self.stop_cm + 5
        can_start = clear or (over and not self.blocked)
        self.clear_count = self.clear_count + 1 if can_start else 0
        if self.clear_count >= CLEAR_SAMPLES:
            self.blocked = False
            self.starts += 1
            self.avoidance_active = False
            self.move("forward", demo_duty(cm))

    def check_timeout(self, now):
        turned = self.phase == "right" and self.stop_at is not None and now >= self.stop_at
        super().check_timeout(now)
        if turned:
            self.phase = "after_turn"
            self.blocked = False


def demo_duty(cm):
    if cm == math.inf or cm <= 70:
        return 0.30
    return 0.35


def show_demo(driver, cm):
    if cm == math.inf:
        distance = "범위 초과"
    elif cm is None:
        distance = "신호 누락"
    else:
        distance = f"{cm:.1f} cm"
    state = {
        "stopped": "정지",
        "forward": "전진",
        "before_reverse": "장애물 정지" if not driver.reversals else "장애물 재감지",
        "reverse": "후진",
        "before_turn": "방향 전환 대기",
        "right": "우회전",
        "after_turn": "회전 후 정지",
    }[driver.phase]
    if driver.phase in ("stopped", "after_turn"):
        state += f" | 출발 확인 {driver.clear_count}/{CLEAR_SAMPLES}"
    elif driver.phase == "reverse":
        state += f" {driver.reversals}회차"
    print(f"{distance} | {state}", flush=True)


class RunTimeout(Exception):
    pass


def end_run(signum, frame):
    raise RunTimeout


def run_session(sensor, motors, panel, telemetry, *, seconds, period, avoid, demo_stop=None):
    demo = demo_stop is not None
    driver = DemoDriver(motors, demo_stop) if demo else DriveController(motors, avoid)
    last_phase = None
    next_log = 0.0
    button = panel.button if panel else None
    active = button is None
    start = next_ping = time.monotonic()
    deadline = start + seconds
    samples = missing = over_range = too_short = 0
    distance = last_sample = None

    def publish(phase):
        near = in_range(distance) and distance <= demo_stop if demo else obstacle_detected(distance)
        telemetry.publish(samples, distance, near, phase)

    def poll(now):
        nonlocal active, distance, last_sample
        if now >= deadline:
            raise RunTimeout
        if button and button.should_toggle(now, active):
            driver.reset()
            if demo:
                driver.avoidance_active = False
            active = not active
            distance = last_sample = None
            print("전방 확인 중" if active else "버튼 정지", flush=True)
            publish("stopped" if active else "idle")
        driver.check_timeout(now)

    try:
        signal.setitimer(signal.ITIMER_REAL, seconds)
        if motors is not None:
            motors.stop()
        publish("stopped" if active else "idle")
        while True:
            now = time.monotonic()
            poll(now)
            # 후진·회전 종료 직전에는 초음파 응답 대기로 정지가 늦어지지 않게 한다.
            can_ping = driver.stop_at is None or driver.stop_at - now > 0.075
            if active and now >= next_ping and can_ping:
                next_ping = now + period
                cm = sensor.read_distance()
                now = time.monotonic()
                poll(now)
                if not active:
                    continue
                if last_sample is not None and now - last_sample > 2.5 * period:
                    driver.reset()
                distance, last_sample = cm, now
                samples += 1
                if cm is None:
                    missing += 1
                elif math.isinf(cm):
                    over_range += 1
                elif cm < MIN_CM:
                    too_short += 1
                driver.update(cm, now)
                publish(driver.motion)
                if demo and (last_phase != driver.phase or now >= next_log):
                    show_demo(driver, cm)
                    last_phase = driver.phase
                    next_log = now + 0.4

            if panel:
                sample_time = last_sample - start if last_sample is not None else None
                panel.update(now - start, active, driver.motion, distance, sample_time)

            wake_at = deadline
            if active and can_ping:
                wake_at = min(wake_at, next_ping)
            if panel or not active:
                wake_at = min(wake_at, now + 0.010)
            if driver.stop_at is not None:
                wake_at = min(wake_at, driver.stop_at)
            time.sleep(max(0.0, wake_at - time.monotonic()))
    except RunTimeout:
        pass
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        if motors is not None:
            motors.stop()
        if panel:
            panel.write()

    publish("done")
    elapsed = time.monotonic() - start
    print(
        f"측정 {elapsed:.1f}초 | 총 {samples}회 | 신호 누락 {missing}회 | "
        f"미감지 {over_range}회 | 2cm 미만 {too_short}회"
    )
    if demo:
        print(f"전진 시작 {driver.starts}회 | 정지 기준 {demo_stop:g} cm")
    print(
        f"장애물 정지 {driver.obstacle_stops}회 | 후진 {driver.reversals}회 | "
        f"우회전 {driver.turns}회"
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        allow_abbrev=False,
    )
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--run", action="store_true", help="실제 모터 구동")
    modes.add_argument(
        "--check-panel", action="store_true", help="버튼과 표시등 시험 (부저 선택 가능)"
    )
    parser.add_argument(
        "--seconds", type=float, default=MAX_RUN_SECONDS, help="대기 포함 실행 시간(초)"
    )
    parser.add_argument(
        "--period", type=int, choices=(80, 120), help="측정 주기(ms), 기본 80, 시연 120"
    )
    parser.add_argument(
        "--avoid", action="store_true", help="후진 후 우회전 (후방과 측면 공간 필요)"
    )
    parser.add_argument("--left-scale", type=float, default=1.0, help="왼쪽 바퀴 출력 보정(0.8~1)")
    parser.add_argument(
        "--right-scale", type=float, default=1.0, help="오른쪽 바퀴 출력 보정(0.8~1)"
    )
    parser.add_argument("--panel", action="store_true", help="버튼과 두 LED 사용")
    parser.add_argument("--button", action="store_true", help="버튼으로 주행 시작 및 정지")
    parser.add_argument("--button-high", action="store_true", help="버튼을 누르면 HIGH인 회로")
    parser.add_argument("--leds", action="store_true", help="정지 시 빨강, 직진 시 초록")
    parser.add_argument("--led-low", action="store_true", help="LOW에서 켜지는 LED 사용")
    parser.add_argument(
        "--buzzer", choices=("active", "passive"), help="능동형 또는 수동형 부저 사용"
    )
    parser.add_argument("--buzzer-low", action="store_true", help="LOW에서 울리는 부저 사용")
    parser.add_argument("--demo", action="store_true", help="버튼, LED, 부저와 연속 회피 사용")
    parser.add_argument("--stop-cm", type=int, help="시연 모드 정지 거리 (20~60 cm)")
    parser.add_argument("--warning-cm", type=int, help="시연 모드 경고 시작 거리 (70~120 cm)")
    args = parser.parse_args()
    if args.period is None:
        args.period = 120 if args.demo else 80
    if args.demo:
        if args.check_panel:
            parser.error("시연 모드와 패널 시험은 따로 실행하세요.")
        args.panel = args.avoid = True
        args.buzzer = args.buzzer or "passive"
        args.stop_cm = 20 if args.stop_cm is None else args.stop_cm
        args.warning_cm = 70 if args.warning_cm is None else args.warning_cm
        if not 20 <= args.stop_cm <= 60 or not 70 <= args.warning_cm <= 120:
            parser.error("정지 거리는 20~60 cm, 경고 거리는 70~120 cm입니다.")
    elif args.stop_cm is not None or args.warning_cm is not None:
        parser.error("거리 설정은 --demo와 함께 사용하세요.")
    if not 0 < args.seconds <= MAX_RUN_SECONDS:
        parser.error("실행 시간은 0초 초과, 60초 이하여야 합니다.")
    if not all(0.8 <= scale <= 1 for scale in (args.left_scale, args.right_scale)):
        parser.error("바퀴 출력 보정값은 0.8~1 사이여야 합니다.")
    if args.panel or args.check_panel:
        args.button = args.leds = True
    if args.button_high and not args.button:
        parser.error("--button-high는 버튼을 사용할 때만 지정할 수 있습니다.")
    if args.led_low and not args.leds:
        parser.error("--led-low는 LED를 사용할 때만 지정할 수 있습니다.")
    if args.buzzer_low and not args.buzzer:
        parser.error("--buzzer-low를 쓰려면 --buzzer로 종류를 지정하세요.")
    if args.check_panel and args.avoid:
        parser.error("표시등 시험 중에는 회피 동작을 사용할 수 없습니다.")
    return args


def main():
    args = parse_args()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_on_signal)
    signal.signal(signal.SIGALRM, end_run)

    with ExitStack() as stack:
        try:
            telemetry = claim_hardware(stack)
            if not args.check_panel:
                sensor = stack.enter_context(HCSR04())
        except BlockingIOError:
            raise SystemExit("모터 또는 센서가 사용 중입니다.")

        panel = motors = None
        use_panel = args.button or args.leds or args.buzzer
        if args.run or use_panel:
            from gpiozero.pins.rpigpio import RPiGPIOFactory

            factory = RPiGPIOFactory()
            stack.callback(factory.close)
        if use_panel:
            panel = ControlPanel(stack, factory, args)
        if args.check_panel:
            panel.check(args.seconds)
            return
        if args.run:
            motors = Motors(
                stack, factory, left_scale=args.left_scale, right_scale=args.right_scale
            )
            print("모터 구동 | " + ("장애물 회피" if args.avoid else "장애물 앞 정지"), flush=True)
        else:
            print("주행 판단 시험 (모터 꺼짐)", flush=True)
        if args.demo:
            print(
                f"연속 회피 | 측정 주기 {args.period} ms | 경고 {args.warning_cm} cm | "
                f"정지 {args.stop_cm} cm"
            )
            print(
                f"회피 횟수 제한 없음 | 후진 {REVERSE_SECONDS:g}초 | "
                f"우회전 {TURN_SECONDS:g}초"
            )
            print("범위 초과 시에도 전진할 수 있습니다. 주변을 비우고 직접 지켜보세요.", flush=True)
        if args.button:
            print("버튼을 눌렀다 떼면 출발하고 다시 누르면 정지합니다.", flush=True)

        run_session(
            sensor,
            motors,
            panel,
            telemetry,
            seconds=args.seconds,
            period=args.period / 1000,
            avoid=args.avoid,
            demo_stop=args.stop_cm,
        )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
