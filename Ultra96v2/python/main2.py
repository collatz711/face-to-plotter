#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
자동 모드 — 카메라를 보다가 c 한 번으로 검사부터 드로잉까지.

    python3 main2.py

흐름
    [준비] 오버레이 + 모델 로드
      |
      +-> [감시] 카메라 실시간 검출 (얼굴이 잡히면 LED 점등)
      |      c = 촬영 시도      x = 종료
      |      |
      |      +-- 조건 미달 -> 이유 출력 -> 감시로 복귀 (모터 안 움직임)
      |      |
      |      +-- 조건 통과 -> 카메라 해제 -> 벡터화 -> 미리보기/G-code -> 드로잉
      |                                                                  |
      +---------------- q = 카메라로 복귀 (x = 종료) --------------------+

원점 잡기 단계는 없습니다. 시작 전에 펜을 종이 좌하단에 두세요.
그 자리가 (0,0) 이 되고, 매 드로잉이 끝나면 안전원점 (X_LO, Y_LO) 로 복귀하므로
종이만 갈아 끼우면 계속 찍어낼 수 있습니다.
처음 한 번 WASD 로 맞추고 싶으면 --home 을 붙이세요.

조건은 config2.py 의 AUTO_* 값으로 조정합니다.
루프마다 config2.py 를 다시 읽으므로 프로그램을 켜둔 채 값을 고칠 수 있습니다.
"""

import argparse
import contextlib
import glob
import importlib
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------------
# config2.py 를 config 으로 갈아끼웁니다.
# vectorizer / face_detector / plotter_controller 등은 모두 `import config`
# 를 하므로, 다른 파일을 하나도 고치지 않고 설정만 바꿔 끼울 수 있습니다.
# 반드시 그 모듈들을 import 하기 "전에" 수행해야 합니다.
# ---------------------------------------------------------------------
import config2 as C                                 # noqa: E402
sys.modules["config"] = C

import cv2                                          # noqa: E402
import numpy as np                                  # noqa: E402

import hardware                                     # noqa: E402
from plotter_controller import PlotterController    # noqa: E402
from term_input import RawTerminal                  # noqa: E402


# =====================================================================
@contextlib.contextmanager
def timeout(sec, what):
    """네이티브 호출(cap.read 등) 안에서도 빠져나오기 위한 안전장치.

    OpenCV 가 블로킹 ioctl 안에 있으면 Python 은 Ctrl+C 를 전달하지 못합니다
    (시그널은 바이트코드 사이에서만 처리됨). SIGALRM 은 그 ioctl 을 EINTR 로
    깨우므로 예외를 던질 수 있습니다. 메인 스레드에서만 동작합니다.

    main2.py 안에 두어 face_detector.py 버전에 의존하지 않게 했습니다.
    """
    def _fire(signum, frame):
        raise TimeoutError(f"{what} 가 {sec}초 안에 끝나지 않았습니다")

    try:
        old = signal.signal(signal.SIGALRM, _fire)
    except ValueError:          # 메인 스레드가 아님 -> 그냥 통과
        yield
        return
    signal.alarm(int(sec))
    try:
        yield
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)


def reload_config():
    """루프마다 config2.py 를 다시 읽습니다.

    .pyc 캐시는 소스의 (mtime 초, 크기) 로만 판단하므로, 값을 같은 자릿수로
    고치면(30 -> 40) 갱신이 안 될 수 있습니다. 캐시를 먼저 지웁니다.
    reload 는 모듈 객체를 제자리에서 갱신하므로 sys.modules["config"] 로
    걸어둔 별칭도 함께 새 값을 보게 됩니다.
    """
    try:
        for f in glob.glob(os.path.join(C.BASE_DIR, "__pycache__",
                                        f"{C.__name__}.*.pyc")):
            try:
                os.remove(f)
            except OSError:
                pass
        importlib.invalidate_caches()
        importlib.reload(C)
        return True
    except Exception as e:
        print(f"  [경고] {C.__name__}.py 를 다시 읽지 못했습니다 ({e}).")
        return False


def cfg(name, default):
    """config2.py 에 항목이 없어도 죽지 않게."""
    return getattr(C, name, default)


# =====================================================================
class AutoStudio:

    def __init__(self, hw, plotter, dry_run=False):
        import face_detector
        self.hw = hw
        self.plotter = plotter
        self.dry_run = dry_run
        self.fd = face_detector
        self.detector = face_detector.FaceDetector(hw.dpu)
        # expand_box / predict_plotter_size 재사용을 위해 인스턴스만 빌림
        self.cropper = face_detector.FaceCapture(self.detector)
        self.drawn = 0
        self.rejected = 0
        self._led_state = None      # 마지막으로 쓴 값 (중복 write 방지)

    # =================================================================
    # LED — 얼굴이 1명 이상 잡히면 점등
    # =================================================================
    def set_led(self, on):
        """상태가 바뀔 때만 실제로 write 합니다.

        프레임마다 부르므로 중복 write 를 걸러야 AXI 트래픽이 낭비되지
        않습니다. 감시 루프가 죽으면 안 되므로 예외는 삼킵니다.
        """
        on = bool(on)
        if self.hw.led_gpio is None or on == self._led_state:
            return
        try:
            self.hw.led_gpio[cfg("LED_BIT", 0)].write(1 if on else 0)
            self._led_state = on
        except Exception:
            pass

    # =================================================================
    # 조건 판정 — 모터를 건드리기 전에 여기서 다 거릅니다
    # =================================================================
    def check_shot(self, frame, bsc):
        """Returns: (crop or None, [거부 사유], 정보 문자열)"""
        boxes, scores, _ = bsc
        fh, fw = frame.shape[:2]

        if len(boxes) == 0:
            return None, ["얼굴이 검출되지 않았습니다"], ""
        if cfg("AUTO_SINGLE_FACE", True) and len(boxes) > 1:
            return None, [f"얼굴이 {len(boxes)}명 잡혔습니다 (1명만 허용)"], ""

        i = int(np.argmax(scores))
        y0, x0, y1, x1 = boxes[i]
        score = float(scores[i])
        bw, bh = x1 - x0, y1 - y0

        bad = []
        if score < cfg("AUTO_MIN_SCORE", 0.45):
            bad.append(f"confidence {score:.2f} < {cfg('AUTO_MIN_SCORE', 0.45)}")
        if min(bw, bh) < cfg("AUTO_MIN_FACE_PX", 90):
            bad.append(f"얼굴이 너무 작습니다 ({int(min(bw, bh))}px "
                       f"< {cfg('AUTO_MIN_FACE_PX', 90)}) — 더 가까이")

        cx0, cy0, cx1, cy1 = self.cropper.expand_box(x0, y0, x1, y1, fw, fh)
        if cfg("AUTO_REJECT_CLIPPED", True) and \
                (cx0 == 0 or cy0 == 0 or cx1 == fw or cy1 == fh):
            bad.append("여백이 화면 밖으로 잘립니다 — 뒤로 물러나거나 중앙으로")

        crop = frame[cy0:cy1, cx0:cx1]
        if crop.size == 0:
            return None, ["크롭이 비었습니다"], ""

        ch, cw = crop.shape[:2]
        aspect = ch / cw
        best = C.USABLE_X_MM / C.USABLE_Y_MM        # 90도 회전 기준 최적 비율
        tol = cfg("AUTO_ASPECT_TOL", 0.60)
        if abs(aspect - best) > tol:
            bad.append(f"종횡비 {aspect:.2f} 가 최적 {best:.2f} 에서 "
                       f"{abs(aspect-best):.2f} 벗어남 — MARGIN_TOP 조절")

        (nw, nh), (rw, rh) = self.fd.predict_plotter_size(cw, ch)
        info = (f"score {score:.2f} | 크롭 {cw}x{ch}px (비율 {aspect:.2f}) | "
                f"90도회전 {rw:.1f}x{rh:.1f}mm")
        return (None if bad else crop), bad, info

    def check_paths(self, paths_steps):
        """벡터화 결과가 그릴 만한지."""
        import vectorizer
        bad = []
        n = len(paths_steps)
        lo = cfg("AUTO_MIN_STROKES", 8)
        hi = cfg("AUTO_MAX_STROKES", 400)
        mx = cfg("AUTO_MAX_MINUTES", 25)
        if n < lo:
            bad.append(f"획이 {n}개뿐입니다 (최소 {lo}) — CANNY_HI 를 낮추세요")
        if n > hi:
            bad.append(f"획이 {n}개입니다 (최대 {hi}) — CANNY_HI 를 올리세요")
        _, sec = vectorizer.estimate(paths_steps)
        if sec / 60 > mx:
            bad.append(f"예상 {sec/60:.1f}분 > 한계 {mx}분 "
                       f"— MIN_STROKE_MM 를 올리세요")
        return bad

    # =================================================================
    # 카메라 감시
    # =================================================================
    def watch(self):
        """
        Returns: 저장된 크롭 경로  |  None(종료 요청)
        반환 시점에 카메라는 반드시 해제된 상태이고 LED 는 꺼져 있습니다.
        """
        backend = cv2.CAP_V4L2 if cfg("CAMERA_BACKEND", "V4L2").upper() == "V4L2" \
            else None
        tmo = cfg("CAMERA_TIMEOUT", 20)

        with timeout(tmo, "카메라 열기"):
            cap = (cv2.VideoCapture(C.CAMERA_INDEX, backend)
                   if backend is not None
                   else cv2.VideoCapture(C.CAMERA_INDEX))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, C.FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, C.FRAME_H)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            raise RuntimeError("카메라를 열 수 없습니다. "
                               "python3 test_camera.py 로 진단하세요.")

        os.makedirs(C.PREVIEW_DIR, exist_ok=True)
        live = os.path.join(C.PREVIEW_DIR, "live.jpg")
        print("\n[감시]  c = 촬영   x = 종료")
        print(f"  구도 확인: {live}")

        fps, t_prev, t_live = 0.0, time.time(), 0.0
        result = None

        try:
            with RawTerminal() as term:
                term.flush()
                while True:
                    with timeout(tmo, "프레임 읽기"):
                        ret, frame = cap.read()
                    if not ret:
                        print("\n  프레임을 읽을 수 없습니다.")
                        break

                    annotated, bsc = self.detector.process_frame(frame)

                    now = time.time()
                    dt = now - t_prev
                    t_prev = now
                    if dt > 0:
                        fps = 0.8 * fps + 0.2 * (1.0 / dt)
                    if C.LIVE_PREVIEW_SEC and now - t_live > C.LIVE_PREVIEW_SEC:
                        cv2.imwrite(live, annotated,
                                    [cv2.IMWRITE_JPEG_QUALITY, C.JPEG_QUALITY])
                        t_live = now

                    n = len(bsc[0])
                    self.set_led(n >= 1)

                    hint = "얼굴 OK" if n == 1 else \
                           ("얼굴 없음" if n == 0 else f"{n}명 (1명만)")
                    led_txt = "ON " if self._led_state else "OFF"
                    print(f"\r  {hint:12s} | LED {led_txt} | FPS {fps:4.1f} | "
                          f"그림 {self.drawn}장 | 거부 {self.rejected}   ",
                          end="", flush=True)

                    k = term.getch(timeout=0) if term.interactive else None
                    if k == "x":
                        break
                    if k != "c":
                        continue

                    # ---- 촬영 시도 ----
                    cd = cfg("AUTO_COUNTDOWN", 0)
                    if cd > 0:
                        for s in range(cd, 0, -1):
                            print(f"\r  {s} ...                              ",
                                  end="", flush=True)
                            time.sleep(1.0)
                            with timeout(tmo, "프레임 읽기"):
                                ret, frame = cap.read()
                        annotated, bsc = self.detector.process_frame(frame)

                    crop, bad, info = self.check_shot(frame, bsc)
                    cv2.imwrite(os.path.join(C.PREVIEW_DIR, "detect_latest.jpg"),
                                annotated)
                    print()
                    if info:
                        print(f"  {info}")
                    if bad:
                        self.rejected += 1
                        for b in bad:
                            print(f"  거부: {b}")
                        print("  자세를 다시 잡고 c 를 누르세요.\n")
                        continue

                    os.makedirs(C.CAPTURE_DIR, exist_ok=True)
                    path = os.path.join(
                        C.CAPTURE_DIR,
                        f"auto_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
                    cv2.imwrite(path, crop)
                    print(f"  통과 -> {os.path.basename(path)}")
                    result = path
                    break
        finally:
            # break / 예외 / 정상 종료 어느 경로로 빠져도 여기를 지납니다.
            # 드로잉 중에 LED 가 켜진 채 남으면 "인식됨" 으로 오해하게 됩니다.
            self.set_led(False)
            cap.release()      # 그리기 전에 반드시 놓는다
        return result

    # =================================================================
    # 벡터화 + 드로잉
    # =================================================================
    def make_and_draw(self, image_path):
        """Returns: True(그렸음) | False(조건 미달 등으로 안 그림)"""
        import gcode_io
        import vectorizer

        print("\n[벡터화]")
        paths_steps, src, edge = vectorizer.process(image_path)
        name = os.path.splitext(os.path.basename(image_path))[0]

        if paths_steps:
            png = vectorizer.save_preview(paths_steps, src, edge, name)
            os.makedirs(C.GCODE_DIR, exist_ok=True)
            gp = os.path.join(C.GCODE_DIR, name + ".gcode")
            gcode_io.gen_gcode(paths_steps, gp)
            print(f"  미리보기 : {png}")
            print(f"  G-code   : {gp}")

        bad = self.check_paths(paths_steps) if paths_steps else ["획이 없습니다"]
        if bad:
            self.rejected += 1
            for b in bad:
                print(f"  거부: {b}")
            return False

        if self.dry_run:
            print("  --dry-run 이므로 그리지 않습니다.")
            return False

        print("\n[드로잉]  중단하려면 Ctrl+C\n")
        self.plotter.goto(C.X_LO, C.Y_LO)
        try:
            self.plotter.draw(paths_steps)
            self.drawn += 1
            return True
        except KeyboardInterrupt:
            print("  드로잉을 중단했습니다.")
            return False

    # =================================================================
    def wait_to_resume(self):
        """드로잉 후 대기. Returns: True(카메라로 복귀) | False(종료)"""
        print("\n" + "-" * 58)
        print("  새 종이를 놓으세요.")
        print("  q = 카메라로 돌아가기    h = 원점 다시 잡기    x = 종료")
        print("-" * 58)
        with RawTerminal() as term:
            if not term.interactive:
                return False
            term.flush()
            while True:
                k = term.getch(timeout=0.2)
                if k is None:
                    continue
                if k == "x":
                    return False
                if k == "h":
                    self.plotter.jog_loop()
                    return True
                if k == "q":
                    return True

    # =================================================================
    def run(self, do_home=False):
        if do_home and not self.dry_run:
            print("\n[원점 잡기]")
            self.plotter.jog_loop()

        while True:
            reload_config()

            path = self.watch()
            if path is None:
                print("\n  종료합니다.")
                return 0

            drew = self.make_and_draw(path)

            if not drew:
                # 종이를 안 썼으므로 바로 감시로 복귀
                continue
            if not self.wait_to_resume():
                return 0


# =====================================================================
def main():
    ap = argparse.ArgumentParser(description="펜 플로터 자동 모드")
    ap.add_argument("--dry-run", action="store_true",
                    help="판정과 미리보기까지만, 모터 안 움직임")
    ap.add_argument("--home", action="store_true",
                    help="시작할 때 한 번 WASD 로 원점 맞추기")
    ap.add_argument("--bit", default=None, help="비트스트림 경로 오버라이드")
    args = ap.parse_args()

    if hasattr(C, "paths_summary"):
        print(C.paths_summary())
    if hasattr(C, "verify"):
        missing = C.verify()
        if missing and not args.bit:
            print("\n다음 파일을 찾을 수 없습니다:")
            for m in missing:
                print(f"  {m}")
            print("config2.py 상단의 경로를 확인하세요.")
            return 1

    hw = hardware.init(bit_path=args.bit, load_model=True)
    plotter = PlotterController(hw.stepper_gpio, hw.servo_gpio)

    print("\n" + "=" * 58)
    print("  자동 모드 — 통과 조건")
    print(f"    confidence >= {cfg('AUTO_MIN_SCORE', 0.45)} / "
          f"얼굴 {'1명만' if cfg('AUTO_SINGLE_FACE', True) else '제한 없음'} / "
          f"박스 짧은변 >= {cfg('AUTO_MIN_FACE_PX', 90)}px")
    print(f"    획 {cfg('AUTO_MIN_STROKES', 8)}~{cfg('AUTO_MAX_STROKES', 400)}개"
          f" / 예상 <= {cfg('AUTO_MAX_MINUTES', 25)}분")
    if not args.home:
        print("  * 원점 잡기 없음 — 펜이 지금 있는 자리가 (0,0) 입니다.")
    print("=" * 58)

    studio = AutoStudio(hw, plotter, dry_run=args.dry_run)
    try:
        return studio.run(do_home=args.home)
    except KeyboardInterrupt:
        print("\n중단됨.")
        return 130
    finally:
        studio.set_led(False)       # 어떤 경로로 끝나도 LED 는 끈다
        plotter.shutdown()
        print(f"  펜 UP / 코일 OFF 완료  "
              f"(그림 {studio.drawn}장, 거부 {studio.rejected})")


if __name__ == "__main__":
    sys.exit(main())
