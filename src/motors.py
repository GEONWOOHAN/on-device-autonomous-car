"""TB6612FNG 모터 제어 및 단독 시험. 실제 구동 시 --run을 지정한다."""

import argparse
import signal
import time
from contextlib import ExitStack

# BCM 번호. 차체 기준 오른쪽 바퀴가 A, 왼쪽이 B다.
STBY = 22
CHANNEL_A = (17, 27, 18)  # IN1, IN2, PWM
CHANNEL_B = (23, 24, 25)
DIRECTIONS = {
    "forward": (True, True),
    "reverse": (False, False),
    "right": (False, True),
}


def stop_on_signal(signum, frame):
    raise SystemExit(128 + signum)


class Motors:
    def __init__(
        self, stack, factory, *, left_scale=1.0, right_scale=1.0, both=True, frequency=800
    ):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice

        def output(pin):
            return stack.enter_context(
                DigitalOutputDevice(pin, initial_value=False, pin_factory=factory)
            )

        self.standby = output(STBY)
        self.channels = []
        pins = (CHANNEL_A, CHANNEL_B) if both else (CHANNEL_A,)
        for (pin1, pin2, pwm_pin), scale in zip(pins, (right_scale, left_scale)):
            in1, in2 = output(pin1), output(pin2)
            pwm = stack.enter_context(
                PWMOutputDevice(pwm_pin, frequency=frequency, initial_value=0, pin_factory=factory)
            )
            self.channels.append((in1, in2, pwm, scale))
        self.direction = None
        stack.callback(self.shutdown)

    def stop(self):
        self.standby.off()
        self.direction = None

    def shutdown(self):
        self.stop()
        for in1, in2, pwm, _ in self.channels:
            pwm.off()
            in1.off()
            in2.off()

    def drive(self, direction, duty):
        forward_flags = DIRECTIONS[direction]
        changing_direction = direction != self.direction
        if changing_direction:
            self.stop()
        for (in1, in2, pwm, scale), forward in zip(self.channels, forward_flags):
            if changing_direction:
                in1.value = forward
                in2.value = not forward
            if abs(pwm.value - duty * scale) > 0.0001:
                pwm.value = duty * scale
        if changing_direction:
            self.standby.on()
            self.direction = direction


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--run", action="store_true", help="라즈베리파이에서 모터 구동")
    parser.add_argument("--both", action="store_true", help="두 바퀴 전진 시험(70%%, 0.8초)")
    parser.add_argument("--direction", choices=("forward", "reverse"), help="A채널 회전 방향")
    parser.add_argument("--speed", type=float, help="A채널 PWM 듀티비(%%), 기본 40")
    parser.add_argument("--seconds", type=float, help="A채널 구동 시간(초), 기본 0.5")
    args = parser.parse_args()

    if args.both and any(v is not None for v in (args.direction, args.speed, args.seconds)):
        parser.error("--both는 단일 모터 옵션과 함께 사용할 수 없습니다.")
    direction = args.direction or "forward"
    speed = args.speed if args.speed is not None else 40
    seconds = args.seconds if args.seconds is not None else 0.5
    if args.both:
        speed, seconds = 70, 0.8
    if not 0 <= speed <= 100:
        parser.error("속도 범위는 0~100%입니다.")
    if not 0 < seconds <= 5:
        parser.error("구동 시간은 0초 초과, 5초 이하여야 합니다.")

    with ExitStack() as stack:
        if args.run:
            from drive_telemetry import claim_hardware
            from gpiozero.pins.rpigpio import RPiGPIOFactory

            for sig in (signal.SIGHUP, signal.SIGTERM):
                signal.signal(sig, stop_on_signal)
            try:
                claim_hardware(stack)
            except BlockingIOError:
                parser.exit(1, "모터 또는 센서가 사용 중입니다.\n")
            factory = RPiGPIOFactory()
        else:
            from gpiozero.pins.mock import MockFactory, MockPWMPin

            factory = MockFactory(pin_class=MockPWMPin)
            print("모의 시험 (모터 전원 출력 없음)")
        stack.callback(factory.close)
        motors = Motors(stack, factory, both=args.both, frequency=100)
        wheels = "양쪽" if args.both else "A채널"
        motion = "전진" if direction == "forward" else "후진"
        print(f"{wheels} {motion} | PWM {speed:g}% | {seconds:g}초", flush=True)
        motors.drive(direction, speed / 100)
        time.sleep(seconds)
    print("모터 시험 종료")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
