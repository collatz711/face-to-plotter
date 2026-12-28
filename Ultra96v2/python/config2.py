# -*- coding: utf-8 -*-
"""
자동 모드(main2.py) 전용 설정.

config.py 와 같은 항목을 갖지만 값만 다릅니다. main2.py 가 기동 시
sys.modules["config"] = config2 로 갈아끼우므로, vectorizer / face_detector /
plotter_controller 등이 `import config` 할 때 이 파일을 보게 됩니다.
따라서 다른 파일은 하나도 수정할 필요가 없습니다.

  python3 main.py   -> config.py  를 사용
  python3 main2.py  -> config2.py 를 사용 (이 파일)

경로는 python/ 폴더 기준 한 단계 위(..)를 가리킵니다.
  0805/
   ├── dpu.bit, dpu.hwh, face_mask_ultra96.xmodel, face_class.txt
   ├── captures/  preview/  gcode/        <- 자동 생성
   └── python/    main.py, main2.py, config.py, config2.py, ...
"""

import os

# =====================================================================
# 경로
#   상대경로는 이 파일이 있는 폴더 기준으로 해석됩니다.
#   (어느 디렉터리에서 python3 main.py 를 실행해도 동일하게 동작)
# =====================================================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))


def path(p):
    """상대경로를 BASE_DIR 기준 절대경로로."""
    return p if os.path.isabs(p) else os.path.normpath(os.path.join(BASE_DIR, p))


BIT_PATH     = path("../board/dpu.bit")                  # DPU + CNC 통합 비트스트림
XMODEL_PATH  = path("../model/face_mask_ultra96.xmodel")
CLASSES_PATH = path("../model/face_class.txt")

CAPTURE_DIR = path("../captures")   # 크롭된 얼굴 저장
PREVIEW_DIR = path("../preview")    # 검출/벡터화 미리보기 PNG
GCODE_DIR   = path("../gcode")

# 비트스트림 안에 있어야 하는 IP 이름
IP_STEPPER = "axi_gpio_0"   # 8bit : X = bit0~3, Y = bit4~7
IP_SERVO   = "axi_gpio_1"   # 21bit: [19:0]=duty, [20]=valid


# =====================================================================
# LED (얼굴 검출 표시)
#   스테퍼와 같은 axi_gpio_0 의 channel2 를 씁니다.
#   channel1 = 스테퍼 코일 8bit / channel2 = LED
#   IP_LED 를 None 으로 두면 LED 기능만 꺼지고 나머지는 그대로 동작합니다.
# =====================================================================
IP_LED      = "axi_gpio_0"
LED_CHANNEL = "channel2"
LED_BIT     = 0


# =====================================================================
# 스테퍼 캘리브레이션
# =====================================================================
STEP_DELAY = 0.03                            # 30ms (탈조 한계 10~20ms)
SEQUENCE   = [0b1010, 0b0110, 0b0101, 0b1001]  # 4상 풀스텝

STEPS_PER_MM = 6.67                          # 0.15mm / step
X_MAX_STEPS  = 240                           # 실측 물리 한계
Y_MAX_STEPS  = 150

X_MAX_MM = X_MAX_STEPS / STEPS_PER_MM        # 36.0
Y_MAX_MM = Y_MAX_STEPS / STEPS_PER_MM        # 22.5

# 드로잉/조그 중 코일 전류를 유지할지.
#   True  = 짧은 이동에서 탈조 방지 (권장). 끝나면 release_coils() 필수
#   False = 이동이 끝날 때마다 코일 OFF (L298N 발열 적음, 탈조 위험)
HOLD_COILS = True

# X축 배선 방향 보정. 좌우가 미리보기와 반대로 나오면 False 로.
X_REVERSE = False


# =====================================================================
# 서보 캘리브레이션 (21비트 PWM IP)
# =====================================================================
DUTY_MIN = 12000     # 0도
DUTY_MAX = 17000     # 180도

PEN_UP_ANGLE   = 0
PEN_DOWN_ANGLE = 180

# 서보가 실제로 다 내려오는 시간. 작으면 획 앞부분이 공중에서 그려집니다.
PEN_SETTLE_DELAY = 0.3


# =====================================================================
# 조그 (원점 맞추기)
# =====================================================================
JOG_DEFAULT = 10
JOG_OPTIONS = [1, 5, 10, 25]     # 키 1/2/3/4 로 선택


# =====================================================================
# 배치 — 물리 끝단에서 MARGIN_STEPS 만큼 안쪽에만 그립니다
# =====================================================================
MARGIN_STEPS = 10

X_LO, X_HI = MARGIN_STEPS, X_MAX_STEPS - MARGIN_STEPS   # 10 ~ 230
Y_LO, Y_HI = MARGIN_STEPS, Y_MAX_STEPS - MARGIN_STEPS   # 10 ~ 140

# 실제로 그림이 들어가는 크기 (mm)
USABLE_X_MM = (X_HI - X_LO) / STEPS_PER_MM   # 33.0
USABLE_Y_MM = (Y_HI - Y_LO) / STEPS_PER_MM   # 19.5


# =====================================================================
# 카메라 / 얼굴 검출
# =====================================================================
CAMERA_INDEX = 0
FRAME_W, FRAME_H = 640, 480
JPEG_QUALITY = 70

# 백엔드를 명시하지 않으면 OpenCV 가 GStreamer/FFMPEG 등을 차례로 탐색하다가
# 응답 없는 장치에서 영영 멈출 수 있습니다. PYNQ 의 USB 웹캠은 V4L2 입니다.
CAMERA_BACKEND = "V4L2"     # "V4L2" | "AUTO"

# 카메라 열기 / 첫 프레임 대기 한계(초). 넘으면 예외로 빠져나옵니다.
# 네이티브 호출 안에서 Ctrl+C 가 안 먹는 상황을 방지하는 안전장치입니다.
CAMERA_TIMEOUT = 20

MODEL_INPUT_SIZE = (512, 512)

# 창을 못 띄우므로 preview/live.jpg 를 주기적으로 갱신해 구도를 확인합니다.
# Jupyter 파일 브라우저에서 열어두고 새로고침하면 됩니다. 0 이면 끔.
LIVE_PREVIEW_SEC = 0.5

# yolo-fastest.cfg 의 [yolo] 블록 값 (classes=2, filters=21=3*(2+5))
ANCHOR_LIST = [12, 18, 37, 49, 52, 132, 115, 73, 119, 199, 242, 238]

SCORE_THRESH = 0.3
NMS_THRESH   = 0.1
MAX_BOXES    = 20

# ---- 크롭 여백 (검출 박스 대비 비율) ----
#   모델이 "얼굴만" 잡아서 머리/머리카락이 잘리므로 박스를 확장합니다.
MARGIN_TOP    = 0.6    # 위쪽 = 이마/머리카락 (잘리면 0.6 -> 0.8)
MARGIN_BOTTOM = 0.10   # 아래쪽 = 턱 밑
MARGIN_SIDE   = 0.15   # 좌우 = 귀/뺨

# 목표 종횡비(세로/가로). None이면 여백만 적용.
#   90도 회전해서 그리므로 USABLE_X_MM / USABLE_Y_MM = 1.69 에 맞추면 꽉 찹니다.
TARGET_ASPECT = None    # 예: 1.69


# =====================================================================
# 윤곽 추출
# =====================================================================
BILATERAL  = True    # 피부톤 노이즈 억제 + 경계 보존
BLUR_K     = 3       # 가우시안 블러 (0=끔, 홀수)
CANNY_HI   = 30      # ★ 선 개수는 거의 이 값이 결정. 낮출수록 선이 많아짐
CANNY_LO   = 10      # 보통 HI의 1/3
CLOSE_K    = 0       # 끊긴 선 잇기 (0=끔, 3 권장)
MIN_LEN    = 2       # 점이 이보다 적은 윤곽은 버림
SMOOTH_WIN = 0       # 이동평균 스무딩 (0=끔)
RDP_EPS    = 0.8     # 점 단순화. 0이면 점만 많아지고 그림은 그대로
MAX_PATHS  = 200     # 긴 순서로 상위 N개

# ---- 방향 ----
ROTATE_90  = True     # 세로 사진을 가로 캔버스에 꽉 채움 (면적 약 1.96배)
ROTATE_DIR = "CW"     # CW = 머리가 오른쪽 / CCW = 머리가 왼쪽
FLIP_X     = False    # True = 좌우 반전
FLIP_Y     = True     # True = 상하 반전

# 이보다 짧은 획은 버립니다.
# 펜 대기 0.3s x 2 가 획마다 붙으므로 짧은 획은 시간만 잡아먹습니다.
MIN_STROKE_MM = 2.0

# 배율을 무엇에 맞출지.
#   False = 이미지 전체 크기 기준 (노트북과 동일). 크롭에 여백이 있으면
#           그 여백만큼 그림이 작아집니다.
#   True  = 실제 추출된 선의 바운딩박스 기준. 여백을 무시하고 꽉 채웁니다.
FIT_TO_CONTENT = False


# =====================================================================
# 자동 모드 (main2.py) — c 한 번으로 검사부터 드로잉까지
#   조건을 하나라도 못 넘기면 그리지 않고 카메라 감시로 돌아갑니다.
# =====================================================================
AUTO_COUNTDOWN = 0          # c 누른 뒤 대기 초 (0 = 즉시 촬영)

# ---- 검출 조건 ----
AUTO_MIN_SCORE = 0.45       # 이 confidence 미만이면 거부
AUTO_SINGLE_FACE = True     # 두 명 이상 잡히면 거부
AUTO_MIN_FACE_PX = 90       # 검출 박스의 짧은 변. 너무 멀면 거부
AUTO_REJECT_CLIPPED = True  # 확장 크롭이 프레임 밖으로 잘리면 거부
AUTO_ASPECT_TOL = 0.60      # 크롭 종횡비가 캔버스 최적비에서 이만큼 벗어나면 거부

# ---- 드로잉 조건 ----
AUTO_MIN_STROKES = 8        # 획이 이보다 적으면 그림이 안 됨
AUTO_MAX_STROKES = 400      # 이보다 많으면 뭉갬
AUTO_MAX_MINUTES = 25       # 예상 소요가 이보다 길면 거부

# ---- 반복 ----
AUTO_REHOME_EACH = False    # True 면 매 장마다 원점을 다시 잡습니다


# =====================================================================
# 진단용 요약 출력
# =====================================================================
def summary():
    return (
        f"캔버스   : {X_MAX_MM:.1f} x {Y_MAX_MM:.1f} mm "
        f"({X_MAX_STEPS} x {Y_MAX_STEPS} 스텝)\n"
        f"사용범위 : {USABLE_X_MM:.1f} x {USABLE_Y_MM:.1f} mm "
        f"(X {X_LO}~{X_HI} / Y {Y_LO}~{Y_HI}, 마진 {MARGIN_STEPS}스텝)\n"
        f"스텝딜레이 {STEP_DELAY*1000:.0f}ms / 펜대기 {PEN_SETTLE_DELAY}s / "
        f"코일유지 {'ON' if HOLD_COILS else 'OFF'}"
    )


def verify():
    """필수 파일이 있는지 확인. Returns: 없는 파일 목록"""
    missing = []
    for label, p in (("비트스트림", BIT_PATH),
                     ("xmodel", XMODEL_PATH)):
        if not os.path.exists(p):
            missing.append(f"{label}: {p}")
    hwh = os.path.splitext(BIT_PATH)[0] + ".hwh"
    if not os.path.exists(hwh):
        missing.append(f"hwh: {hwh}")
    for d in (CAPTURE_DIR, PREVIEW_DIR, GCODE_DIR):
        os.makedirs(d, exist_ok=True)
    return missing


def paths_summary():
    return (f"설정     : {os.path.basename(__file__)}\n"
            f"비트     : {BIT_PATH}\n"
            f"xmodel   : {XMODEL_PATH}\n"
            f"클래스   : {CLASSES_PATH}\n"
            f"캡처/미리보기/G-code : {CAPTURE_DIR} | {PREVIEW_DIR} | {GCODE_DIR}")
