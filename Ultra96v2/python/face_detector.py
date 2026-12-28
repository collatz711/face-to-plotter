# -*- coding: utf-8 -*-
"""
DPU 얼굴 검출 + 캡처.

노트북 셀 6/8/10/14 를 합쳤습니다. ipywidgets 은 전부 제거했고
키 입력은 term_input.RawTerminal, 화면 확인은 파일 저장으로 대체합니다.

DPU 텐서 버퍼는 FaceDetector.__init__ 에서 한 번만 할당합니다
(프레임마다 재할당하면 느려지고 메모리가 튑니다).

FaceCapture 는 led_gpio 를 선택적으로 받습니다. 넘기지 않으면 LED 없이
기존과 똑같이 동작하므로 예전 호출부를 고칠 필요가 없습니다.
    cap = FaceCapture(detector)                    # LED 없음 (기존)
    cap = FaceCapture(detector, led_gpio=hw.led_gpio)   # LED 연동
"""

import colorsys
import os
import random
import time

import cv2
import numpy as np

import config as C
import yolo_utils as Y
from term_input import RawTerminal


# =====================================================================
class FaceDetector:

    def __init__(self, dpu, classes_path=None, verbose=True):
        self.dpu = dpu
        self.input_size = C.MODEL_INPUT_SIZE
        self.anchors = np.array(C.ANCHOR_LIST).reshape(-1, 2)

        classes_path = classes_path or C.CLASSES_PATH
        self._ensure_classes(classes_path)
        self.class_names = Y.get_class(classes_path)
        self.colors = self._make_colors(len(self.class_names))

        # ---- DPU 텐서 (한 번만) ----
        in_t = dpu.get_input_tensors()
        out_t = dpu.get_output_tensors()
        self.shape_in = tuple(in_t[0].dims)
        self.shape_out0 = tuple(out_t[0].dims)
        self.shape_out1 = tuple(out_t[1].dims)

        self.input_data = [np.empty(self.shape_in, dtype=np.float32, order="C")]
        self.output_data = [
            np.empty(self.shape_out0, dtype=np.float32, order="C"),
            np.empty(self.shape_out1, dtype=np.float32, order="C"),
        ]

        if verbose:
            print(f"  DPU 입력 : {self.shape_in}")
            print(f"  DPU 출력 : {self.shape_out0}  {self.shape_out1}")
            print(f"  클래스   : {self.class_names}")
            # grid 가 큰 쪽이 [0] 이면 ANCHOR_MASK 순서가 뒤집혀 있는 것
            if self.shape_out0[1] > self.shape_out1[1]:
                print("  [경고] 출력[0]의 grid 가 더 큽니다. 검출이 이상하면 "
                      "yolo_utils.ANCHOR_MASK 순서를 뒤집으세요.")

    # -----------------------------------------------------------------
    @staticmethod
    def _ensure_classes(path):
        if os.path.exists(path):
            return
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        with open(path, "w") as f:
            f.write("without_mask\nwith_mask\n")
        print(f"  클래스 파일이 없어 기본값으로 생성: {path}")

    @staticmethod
    def _make_colors(n):
        hsv = [(1.0 * x / n, 1., 1.) for x in range(n)]
        cols = [tuple(int(v * 255) for v in colorsys.hsv_to_rgb(*h)) for h in hsv]
        random.seed(0)
        random.shuffle(cols)
        random.seed(None)
        return cols

    # -----------------------------------------------------------------
    def process_frame(self, frame, annotate=True):
        """
        Returns: (표시용 이미지, (boxes, scores, classes))
                 boxes 는 [y_min, x_min, y_max, x_max] (원본 프레임 좌표)
        """
        image_size = frame.shape[:2]
        image_data = np.array(Y.pre_process(frame, self.input_size),
                              dtype=np.float32)

        self.input_data[0][0, ...] = image_data.reshape(self.shape_in[1:])
        job_id = self.dpu.execute_async(self.input_data, self.output_data)
        self.dpu.wait(job_id)

        yolo_outputs = [np.reshape(self.output_data[0], self.shape_out0),
                        np.reshape(self.output_data[1], self.shape_out1)]
        boxes, scores, classes = Y.evaluate(
            yolo_outputs, image_size, self.class_names, self.anchors)

        if not annotate:
            return frame, (boxes, scores, classes)

        out = frame.copy()
        for i, box in enumerate(boxes):
            y0, x0, y1, x1 = box
            color = self.colors[int(classes[i])]
            cv2.rectangle(out, (int(x0), int(y0)), (int(x1), int(y1)), color, 2)
            cv2.putText(out, f"{self.class_names[int(classes[i])]} {scores[i]:.2f}",
                        (int(x0), max(int(y0) - 8, 0)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        cv2.putText(out, f"Faces: {len(boxes)}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return out, (boxes, scores, classes)


# =====================================================================
def predict_plotter_size(crop_w, crop_h):
    """이 크롭이 실제로 몇 mm 로 그려질지 (회전 없음 / 90도 회전).
    노트북은 물리 한계(37.5x22.5)를 썼지만 마진을 빼야 실제값입니다."""
    def fit(w, h):
        s = min(C.USABLE_X_MM / w, C.USABLE_Y_MM / h)
        return w * s, h * s
    return fit(crop_w, crop_h), fit(crop_h, crop_w)


class FaceCapture:
    """
    카메라를 열고 실시간 검출, c 를 누르면 얼굴을 크롭해 저장.

    창을 띄우지 않으므로 확인은 파일로 합니다.
      preview/live.jpg          약 LIVE_PREVIEW_SEC 마다 갱신 (구도 잡기용)
      preview/detect_latest.jpg 마지막 캡처 순간의 박스 그려진 프레임
      captures/face_*.jpg       크롭 결과 (실제 드로잉 입력)

    led_gpio 를 넘기면 얼굴이 1명 이상 잡히는 동안 LED 가 켜집니다.
    """

    def __init__(self, detector, save_dir=None, camera_index=None,
                 led_gpio=None):
        self.detector = detector
        self.save_dir = save_dir or C.CAPTURE_DIR
        self.camera_index = C.CAMERA_INDEX if camera_index is None else camera_index
        os.makedirs(self.save_dir, exist_ok=True)
        os.makedirs(C.PREVIEW_DIR, exist_ok=True)
        self.saved = []
        self.led_gpio = led_gpio
        self._led_state = None

    # -----------------------------------------------------------------
    def set_led(self, on):
        """상태가 바뀔 때만 write. 루프가 죽지 않도록 예외는 삼킵니다."""
        on = bool(on)
        if self.led_gpio is None or on == self._led_state:
            return
        try:
            self.led_gpio[getattr(C, "LED_BIT", 0)].write(1 if on else 0)
            self._led_state = on
        except Exception:
            pass

    # -----------------------------------------------------------------
    def expand_box(self, x_min, y_min, x_max, y_max, fw, fh):
        """검출 박스에 여백을 붙이고, 필요하면 목표 종횡비까지 맞춘다."""
        bw, bh = x_max - x_min, y_max - y_min
        x_min -= bw * C.MARGIN_SIDE
        x_max += bw * C.MARGIN_SIDE
        y_min -= bh * C.MARGIN_TOP        # 이미지 좌표는 위가 0
        y_max += bh * C.MARGIN_BOTTOM

        if C.TARGET_ASPECT:
            cw, ch = x_max - x_min, y_max - y_min
            cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
            if ch / cw < C.TARGET_ASPECT:      # 너무 납작 -> 세로를 늘림
                ch = cw * C.TARGET_ASPECT
            else:                              # 너무 홀쭉 -> 가로를 늘림
                cw = ch / C.TARGET_ASPECT
            x_min, x_max = cx - cw / 2, cx + cw / 2
            y_min, y_max = cy - ch / 2, cy + ch / 2

        return (max(0, int(round(x_min))), max(0, int(round(y_min))),
                min(fw, int(round(x_max))), min(fh, int(round(y_max))))

    # -----------------------------------------------------------------
    def _save_crops(self, frame, annotated, bsc):
        boxes, scores, _ = bsc
        if len(boxes) == 0:
            print("\n  검출된 얼굴이 없어 캡처하지 않았습니다.")
            return

        fh, fw = frame.shape[:2]
        stamp = time.strftime("%Y%m%d_%H%M%S")
        cv2.imwrite(os.path.join(C.PREVIEW_DIR, "detect_latest.jpg"), annotated)
        print()

        for i, box in enumerate(boxes):
            y_min, x_min, y_max, x_max = box
            cx0, cy0, cx1, cy1 = self.expand_box(x_min, y_min, x_max, y_max, fw, fh)
            crop = frame[cy0:cy1, cx0:cx1]
            if crop.size == 0:
                print(f"  [{i}] 크롭이 비어 건너뜀")
                continue

            ch, cw = crop.shape[:2]
            fname = f"face_{stamp}_{i}.jpg"
            fpath = os.path.join(self.save_dir, fname)
            cv2.imwrite(fpath, crop)
            self.saved.append(fpath)

            aspect = ch / cw
            (nw, nh), (rw, rh) = predict_plotter_size(cw, ch)
            best = C.USABLE_X_MM / C.USABLE_Y_MM

            print(f"  [{len(self.saved)}] {fname}   score={scores[i]:.2f}")
            print(f"      크롭   : {cw} x {ch} px  (세로/가로 {aspect:.2f})")
            print(f"      플로터 : 90도회전 {rw:.1f} x {rh:.1f} mm  |  "
                  f"회전없음 {nw:.1f} x {nh:.1f} mm")
            if cx0 == 0 or cy0 == 0 or cx1 == fw or cy1 == fh:
                print("      주의: 여백이 프레임 경계에 잘렸습니다 "
                      "(얼굴을 화면 중앙/멀리 두세요)")
            if abs(aspect - best) > 0.35:
                print(f"      참고: 최적 비율은 {best:.2f} 입니다 "
                      f"-> MARGIN_TOP 조절")

    # -----------------------------------------------------------------
    def run(self):
        """Returns: 저장된 크롭 경로 리스트 (없으면 빈 리스트)"""
        cap = cv2.VideoCapture(self.camera_index)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, C.FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, C.FRAME_H)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            raise RuntimeError(f"카메라를 열 수 없습니다 (index={self.camera_index})")

        live_path = os.path.join(C.PREVIEW_DIR, "live.jpg")
        print("\n[캡처]  c = 캡처   q = 완료")
        print(f"  구도 확인: {live_path} (약 {C.LIVE_PREVIEW_SEC}초마다 갱신)")

        fps, t_prev, t_live = 0.0, time.time(), 0.0
        try:
            with RawTerminal() as term:
                term.flush()
                while True:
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

                    if now - t_live > C.LIVE_PREVIEW_SEC:
                        cv2.imwrite(live_path, annotated,
                                    [cv2.IMWRITE_JPEG_QUALITY, C.JPEG_QUALITY])
                        t_live = now

                    n = len(bsc[0])
                    self.set_led(n >= 1)

                    led_txt = "ON " if self._led_state else "OFF"
                    print(f"\r  검출 {n}명 | LED {led_txt} | FPS {fps:4.1f} | "
                          f"캡처 {len(self.saved)}장    ", end="", flush=True)

                    k = term.getch(timeout=0) if term.interactive else None
                    if k == "c":
                        self._save_crops(frame, annotated, bsc)
                    elif k == "q":
                        break
        finally:
            # 어떤 경로로 빠져나와도 LED 와 카메라는 정리한다
            self.set_led(False)
            cap.release()

        print(f"\n  캡처 종료 — 총 {len(self.saved)}장\n")
        return self.saved


# =====================================================================
def latest_capture(directory=None):
    """captures/ 의 최신 이미지 경로 (파일명 기준. mtime 은 복사로 바뀌므로)."""
    import glob
    directory = directory or C.CAPTURE_DIR
    fs = sorted(glob.glob(os.path.join(directory, "*.jpg")) +
                glob.glob(os.path.join(directory, "*.png")),
                key=os.path.basename)
    return fs[-1] if fs else None
