"""시작·정지 버튼과 주행 상태 표시등, 거리 경고음."""

import math
import time
from threading import Event

from hcsr04 import in_range

# BCM 번호
BUTTON_PIN = 26
RED_PIN = 20
GREEN_PIN = 21
BUZZER_PIN = 16

WARNING_CM = 70.0
BEEP_DURATION = 0.080
WARNING_HOLD = 0.20
BUZZER_HZ = 2000


def beep_interval(cm, phase):
    if not in_range(cm):
        return None
    avoiding = phase in ("reverse", "right")
    if cm > WARNING_CM:
        return 0.35 if avoiding else None

    # 전진 중 70cm에서 0.9초마다 울리고, 가까워질수록 간격을 줄인다.
    interval = 0.16 + 0.74 * (cm / WARNING_CM) ** 2
    return min(interval, 0.35) if avoiding else interval


class StartButton:
    """출발은 버튼을 눌렀다 뗐을 때, 정지는 누른 순간에 처리한다."""

    def __init__(self, button):
        self.button = button
        self.press_event = Event()
        button.when_pressed = self.press_event.set
        self.pressed = None
        self.changed_at = 0.0
        self.ready = False
        self.press_confirmed = False

    def should_toggle(self, now, running):
        pressed = self.button.is_pressed
        if pressed != self.pressed:
            self.pressed = pressed
            self.changed_at = now

        # 초음파 응답을 기다리는 사이에 짧게 누른 경우도 정지한다.
        if running and self.ready and (pressed or self.press_event.is_set()):
            self.ready = self.press_confirmed = False
            self.changed_at = now
            return True

        stable_time = now - self.changed_at
        if pressed:
            if self.ready and stable_time >= 0.035:
                self.press_confirmed = True
            return False
        if stable_time < 0.080:
            return False

        start = self.ready and self.press_confirmed
        if not self.ready or self.press_confirmed:
            self.press_event.clear()
        self.ready = True
        self.press_confirmed = False
        return start


class ControlPanel:
    def __init__(self, stack, factory, args):
        from gpiozero import Button, DigitalOutputDevice, PWMOutputDevice

        def output(pin, active_low):
            return stack.enter_context(
                DigitalOutputDevice(
                    pin, active_high=not active_low, initial_value=False, pin_factory=factory
                )
            )

        self.button = None
        self.red = self.green = self.buzzer = None
        self.buzzer_level = 0.5 if args.buzzer == "passive" else 1.0
        if args.button:
            button = stack.enter_context(
                Button(BUTTON_PIN, pull_up=not args.button_high, pin_factory=factory)
            )
            self.button = StartButton(button)
        if args.leds:
            self.red = output(RED_PIN, args.led_low)
            self.green = output(GREEN_PIN, args.led_low)
        if args.buzzer == "passive":
            self.buzzer = stack.enter_context(
                PWMOutputDevice(
                    BUZZER_PIN,
                    frequency=BUZZER_HZ,
                    active_high=not args.buzzer_low,
                    initial_value=0,
                    pin_factory=factory,
                )
            )
        elif args.buzzer:
            self.buzzer = output(BUZZER_PIN, args.buzzer_low)

        self.warning_cm = getattr(args, "warning_cm", None)
        self.last_output = None
        self.last_beep = -math.inf
        self.beep_until = 0.0
        self.last_interval = None
        self.hold_until = -math.inf
        self.show_log = args.leds and args.buzzer is not None and not args.run
        self.next_log = 0.0
        stack.callback(self.write)

    def write(self, red=False, green=False, sound=False):
        if (red, green, sound) == self.last_output:
            return
        if self.red is not None:
            self.red.value = red
            self.green.value = green
        if self.buzzer is not None:
            self.buzzer.value = self.buzzer_level if sound else 0
        self.last_output = red, green, sound

    def show_demo(self, elapsed, phase, cm, sample_time):
        if cm != math.inf and not in_range(cm):
            self.last_interval = None
            self.beep_until = elapsed
            self.write(red=elapsed % 0.5 < 0.25)
            return

        moving_back = phase in ("reverse", "right")
        if in_range(cm) and cm <= self.warning_cm:
            self.last_interval = 0.16 + 0.74 * (cm / self.warning_cm) ** 2
            self.hold_until = sample_time + WARNING_HOLD
        elif cm != math.inf or elapsed >= self.hold_until:
            self.last_interval = None
        interval = self.last_interval
        if moving_back:
            interval = min(interval or 0.35, 0.35)

        if interval is None:
            self.last_beep = -math.inf
            self.beep_until = elapsed
        elif elapsed - self.last_beep >= interval:
            self.last_beep = elapsed
            self.beep_until = elapsed + BEEP_DURATION

        beep = elapsed < self.beep_until
        self.write(
            red=beep if interval is not None else phase != "forward",
            green=phase == "forward",
            sound=beep,
        )

    def update(self, elapsed, active, phase, cm, sample_time):
        if not active:
            self.last_beep = -math.inf
            self.last_interval = None
            self.write(red=True)
            return

        if self.warning_cm is not None:
            self.show_demo(elapsed, phase, cm, sample_time)
            return

        valid = in_range(cm)
        forward = valid and phase == "forward"
        interval = beep_interval(cm, phase)

        # 순간적인 미감지 때만 경고음을 유지한다. 주행 판단은 실제 측정값만 쓴다.
        if valid and cm <= WARNING_CM:
            self.last_interval = interval
            self.hold_until = sample_time + WARNING_HOLD
        elif cm == math.inf and elapsed < self.hold_until:
            interval = self.last_interval
        else:
            self.last_interval = None

        if interval is None:
            self.beep_until = elapsed
        elif elapsed - self.last_beep >= interval:
            self.last_beep = elapsed
            self.beep_until = elapsed + BEEP_DURATION

        if not valid and interval is None:
            self.write(red=elapsed % 0.50 < 0.25)
        else:
            self.write(red=not forward, green=forward, sound=elapsed < self.beep_until)

        if self.show_log and elapsed >= self.next_log:
            self.next_log = elapsed + 0.40
            self.print_status(cm, forward, interval)

    @staticmethod
    def print_status(cm, forward, interval):
        if in_range(cm):
            color = "초록" if forward else "빨강"
            sound = "무음" if interval is None else f"{interval:.2f}초 간격"
            print(f"{cm:5.1f} cm | LED {color} | 부저 {sound}", flush=True)
        elif interval is not None:
            print(f"미감지 | LED 빨강 | 부저 {interval:.2f}초 간격 유지", flush=True)
        else:
            if cm is None:
                reason = "신호 누락"
            elif math.isinf(cm):
                reason = "미감지"
            else:
                reason = "2cm 미만"
            print(f"{reason} | LED 빨강 점멸 | 부저 무음", flush=True)

    def check(self, seconds):
        print("표시등 시험 | 빨강 1초, 초록 1초 후 버튼으로 전환", flush=True)
        start = time.monotonic()
        green = False
        while True:
            now = time.monotonic()
            elapsed = now - start
            if elapsed >= seconds:
                return
            if elapsed < 2:
                self.write(red=elapsed < 1, green=elapsed >= 1, sound=1 <= elapsed < 1.15)
            else:
                if self.button.should_toggle(now, green):
                    green = not green
                    print("초록" if green else "빨강", flush=True)
                self.write(red=not green, green=green)
            time.sleep(0.01)
