# Face to Plotter - Ultra96-V2

얼굴 검출부터 모터 제어까지 Ultra96-V2 보드 하나에서 처리하는 펜 플로터입니다.
DPU와 모터 제어 회로를 하나의 비트스트림(`dpu.bit`)에 넣었습니다.

## 처리 흐름

USB 웹캠 → 얼굴 검출(DPU) → 윤곽 추출(OpenCV Canny) → 경로 생성 → 모터 구동(AXI GPIO, PWM IP)

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `debugging/` | 단계별 점검용 노트북 |
| `python/` | 터미널 실행용 코드 |
| `model/` | 얼굴 검출 모델과 클래스 이름 |
| `board/` | 비트스트림 (`.bit`, `.hwh`, `.xclbin`) |

## 하드웨어

| 항목 | 내용 |
|---|---|
| 스텝모터 X, Y | `axi_gpio_0` (8bit, X = 0~3, Y = 4~7), L298N |
| 펜 서보 | `axi_gpio_1` (21bit) → PWM IP |
| 그리기 영역 | 36.0 x 22.5 mm |

## 실행 방법

PYNQ와 `pynq_dpu`가 설치된 Ultra96-V2에서 실행합니다.

- 노트북: `debugging/face_to_plotter_debug.ipynb`를 위에서부터 실행
- 터미널: `cd python && python3 main2.py`
