# -*- coding: utf-8 -*-
"""
펜 플로터 하드웨어 제어.

노트북의 전역 변수(x_pos, y_pos, x_phase_idx, y_phase_idx, current_angle,
FREE_MODE)를 전부 인스턴스 변수로 옮겼습니다. 모듈이 갈라진 뒤에도
global 문 때문에 상태가 어긋나는 일을 막기 위해서입니다.

노트북 대비 고친 것
  1) move_x/move_y 가 HOLD_COILS 를 무시하고 항상 코일을 껐던 문제
     -> goto() 와 동일하게 hold_coils 를 따릅니다. (조그 중 탈조 방지)
  2) reset_position() 이 코일을 꺼서 원점을 재지정하는 순간 홀딩 토크가
     사라지던 문제 -> 기본적으로 코일 상태를 건드리지 않습니다.
"""

import time

import config as C
from term_input import RawTerminal, is_enter


class PlotterController:

    def __init__(self, stepper_gpio, servo_gpio):
        self.gpio = stepper_gpio
        self.servo = servo_gpio

        # ---- 위치 상태 ----
        self.x_pos = 0
        self.y_pos = 0
        self.x_phase = 0
        self.y_phase = 0

        # ---- 모드 ----
        self.free_mode = False          # True 면 X/Y 범위 제한 무시
        self.hold_coils = C.HOLD_COILS
        self.jog = C.JOG_DEFAULT

        # ---- 서보 ----
        self.current_angle = None       # 아직 명령을 안 보낸 상태

    # =================================================================
    # 스테퍼 저수준
    # =================================================================
    def _write_x(self, idx):
        seq = C.SEQUENCE[3 - idx] if C.X_REVERSE else C.SEQUENCE[idx]
        self.gpio.write(seq, 0x0F)

    def _write_y(self, idx):
        self.gpio.write(C.SEQUENCE[idx] << 4, 0xF0)

    def release_coils(self):
        """코일 전류 차단 — 드로잉이 끝나면 반드시 호출 (L298N 발열)."""
        self.gpio.write(0, 0xFF)

    def _idle(self, mask):
        """이동 종료 시 코일 처리. hold_coils 면 마지막 상(相)을 유지."""
        if not self.hold_coils:
            self.gpio.write(0, mask)

    def _clamp(self, x, y):
        if self.free_mode:
            return x, y
        return (max(0, min(C.X_MAX_STEPS, x)),
                max(0, min(C.Y_MAX_STEPS, y)))

    # -----------------------------------------------------------------
    def move_x(self, steps, direction=1):
        """한계에 닿으면 거부하지 않고 한계까지만 이동."""
        target = self.x_pos + steps * direction
        if not self.free_mode:
            target = max(0, min(C.X_MAX_STEPS, target))
        d = 1 if target > self.x_pos else -1
        for _ in range(abs(target - self.x_pos)):
            self.x_phase = (self.x_phase + d) % 4
            self._write_x(self.x_phase)
            time.sleep(C.STEP_DELAY)
        self._idle(0x0F)
        self.x_pos = target

    def move_y(self, steps, direction=1):
        target = self.y_pos + steps * direction
        if not self.free_mode:
            target = max(0, min(C.Y_MAX_STEPS, target))
        d = 1 if target > self.y_pos else -1
        for _ in range(abs(target - self.y_pos)):
            self.y_phase = (self.y_phase + d) % 4
            self._write_y(self.y_phase)
            time.sleep(C.STEP_DELAY)
        self._idle(0xF0)
        self.y_pos = target

    def goto(self, target_x, target_y):
        """Bresenham 으로 X/Y 동시 이동. 밟은 스텝 수를 반환."""
        target_x, target_y = self._clamp(int(round(target_x)),
                                         int(round(target_y)))
        dx = abs(target_x - self.x_pos)
        dy = abs(target_y - self.y_pos)
        if dx == 0 and dy == 0:
            return 0

        sx = 1 if target_x > self.x_pos else -1
        sy = 1 if target_y > self.y_pos else -1
        over = 0

        if dx >= dy:
            for _ in range(dx):
                self.x_phase = (self.x_phase + sx) % 4
                self._write_x(self.x_phase)
                over += dy
                if over >= dx:
                    over -= dx
                    self.y_phase = (self.y_phase + sy) % 4
                    self._write_y(self.y_phase)
                time.sleep(C.STEP_DELAY)
        else:
            for _ in range(dy):
                self.y_phase = (self.y_phase + sy) % 4
                self._write_y(self.y_phase)
                over += dx
                if over >= dy:
                    over -= dy
                    self.x_phase = (self.x_phase + sx) % 4
                    self._write_x(self.x_phase)
                time.sleep(C.STEP_DELAY)

        self.x_pos, self.y_pos = target_x, target_y
        if not self.hold_coils:
            self.release_coils()
        return max(dx, dy)

    def reset_position(self):
        """지금 펜이 있는 자리를 (0,0)으로 재지정. 코일은 건드리지 않음."""
        self.x_pos = self.y_pos = 0
        self.x_phase = self.y_phase = 0

    # =================================================================
    # 서보 저수준
    # =================================================================
    def set_duty(self, duty, valid=1):
        self.servo.write((valid << 20) | (duty & 0xFFFFF), 0x1FFFFF)

    def set_servo_angle(self, angle_deg, wait=True):
        angle_deg = max(0, min(180, angle_deg))
        duty = int(C.DUTY_MIN + (C.DUTY_MAX - C.DUTY_MIN) * (angle_deg / 180))
        self.set_duty(duty)
        self.current_angle = angle_deg
        if wait:
            time.sleep(C.PEN_SETTLE_DELAY)

    def pen_up(self):
        self.set_servo_angle(C.PEN_UP_ANGLE)

    def pen_down(self):
        self.set_servo_angle(C.PEN_DOWN_ANGLE)

    # =================================================================
    # 안전 종료 — 어떤 경로로 끝나든 이걸 부릅니다
    # =================================================================
    def shutdown(self):
        try:
            self.pen_up()
        except Exception:
            pass
        try:
            self.release_coils()
        except Exception:
            pass

    # =================================================================
    # 조그 (원점 맞추기) — ipywidgets UI 를 터미널로 대체
    # =================================================================
    HELP = (
        "  w/a/s/d = 이동      q = 펜 UP      e = 펜 DOWN\n"
        "  1/2/3/4 = 조그 1/5/10/25 스텝      f = 자유이동 토글\n"
        "  r = 현재 위치를 (0,0)으로          o = 코일 OFF\n"
        "  h = 안전원점으로 이동              Enter = 완료\n"
    )

    def _status(self):
        warn = ""
        if not self.free_mode:
            if self.x_pos in (0, C.X_MAX_STEPS):
                warn += "  [X 한계]"
            if self.y_pos in (0, C.Y_MAX_STEPS):
                warn += "  [Y 한계]"
        mode = "  **자유이동**" if self.free_mode else ""
        pen = "-" if self.current_angle is None else f"{self.current_angle}도"
        return (f"위치 ({self.x_pos:4d}, {self.y_pos:4d})  |  "
                f"한계 X 0~{C.X_MAX_STEPS} Y 0~{C.Y_MAX_STEPS}  |  "
                f"펜 {pen}  |  조그 {self.jog}스텝{mode}{warn}")

    def _show(self):
        # \r 로 같은 줄을 덮어씁니다. 뒤 공백은 이전 문구 잔상 제거용.
        print("\r  " + self._status() + " " * 12, end="", flush=True)

    def jog_loop(self):
        """
        원점 잡는 순서
          1) f 로 자유이동 켜기 -> 펜을 좌하단 근처로 (끝까지 밀지 말 것)
          2) f 로 다시 끄기
          3) r 로 현재 위치를 (0,0) 으로 지정
          4) Enter
        """
        print("\n[원점 맞추기]")
        print(self.HELP)

        with RawTerminal() as term:
            if not term.interactive:
                print("  실시간 입력 불가 — 조그를 건너뜁니다.")
                return
            term.flush()
            self._show()

            while True:
                k = term.getch(timeout=0.1)
                if k is None:
                    continue

                if is_enter(k):
                    break
                elif k == "w":
                    self.move_y(self.jog, +1)
                elif k == "s":
                    self.move_y(self.jog, -1)
                elif k == "a":
                    self.move_x(self.jog, -1)
                elif k == "d":
                    self.move_x(self.jog, +1)
                elif k == "q":
                    self.pen_up()
                elif k == "e":
                    self.pen_down()
                elif k in "1234":
                    self.jog = C.JOG_OPTIONS[int(k) - 1]
                elif k == "f":
                    self.free_mode = not self.free_mode
                elif k == "r":
                    self.reset_position()
                elif k == "o":
                    self.release_coils()
                elif k == "h":
                    self.free_mode = False
                    self.goto(C.X_LO, C.Y_LO)
                elif k == "?":
                    print("\n" + self.HELP)

                self._show()

        self.free_mode = False
        print(f"\n  원점 확정: ({self.x_pos}, {self.y_pos})\n")

    # =================================================================
    # 드로잉
    # =================================================================
    def draw(self, paths_steps, progress=10):
        """paths_steps: [np.ndarray(N,2) int, ...] — 스텝 좌표 획 목록."""
        if not paths_steps:
            print("  그릴 획이 없습니다.")
            return

        t0 = time.time()
        try:
            self.pen_up()
            for i, p in enumerate(paths_steps, 1):
                self.goto(int(p[0][0]), int(p[0][1]))   # 펜 올린 채 시작점으로
                self.pen_down()
                for (x, y) in p[1:]:
                    self.goto(int(x), int(y))
                self.pen_up()
                if progress and i % progress == 0:
                    el = time.time() - t0
                    eta = el / i * (len(paths_steps) - i)
                    print(f"  {i}/{len(paths_steps)} 획  "
                          f"({el/60:.1f}분 경과, 남은 시간 약 {eta/60:.1f}분)")
        except KeyboardInterrupt:
            print("\n  중단 — 펜을 올립니다.")
            raise
        finally:
            self.shutdown()

        self.goto(C.X_LO, C.Y_LO)      # 물리 끝단이 아니라 안전 원점으로
        self.release_coils()
        print(f"  완료: {len(paths_steps)}획 / {(time.time()-t0)/60:.1f}분")

    # =================================================================
    # 자가 진단
    # =================================================================
    def test_square(self, size=100):
        """size 스텝 정사각형. X/Y 스텝 크기가 같은지 눈으로 확인용."""
        x0 = max(C.X_LO, min(self.x_pos, C.X_HI - size))
        y0 = max(C.Y_LO, min(self.y_pos, C.Y_HI - size))
        print(f"  ({x0},{y0}) 에서 {size}스텝 정사각형 "
              f"({size/C.STEPS_PER_MM:.1f}mm)")
        try:
            self.pen_up()
            self.goto(x0, y0)
            self.pen_down()
            for tx, ty in ((x0 + size, y0), (x0 + size, y0 + size),
                           (x0, y0 + size), (x0, y0)):
                self.goto(tx, ty)
        finally:
            self.shutdown()
        print("  완료 — 종이에서 가로/세로 길이를 재보세요.")

    def test_pen(self, cycles=3):
        """펜 업/다운 반복. PEN_SETTLE_DELAY 와 각도 확인용."""
        try:
            for i in range(1, cycles + 1):
                print(f"  {i}/{cycles}  DOWN")
                self.pen_down()
                time.sleep(0.4)
                print(f"  {i}/{cycles}  UP")
                self.pen_up()
                time.sleep(0.4)
        finally:
            self.shutdown()
