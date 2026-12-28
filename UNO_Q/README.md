# Face to Plotter - Arduino UNO Q

웹캠으로 찍은 얼굴을 윤곽선으로 바꿔 펜 플로터로 그립니다.
얼굴 검출과 G-code 생성은 PC가, 모터 구동은 UNO Q가 맡습니다.

## 폴더 구성
| 경로 | 내용 |
|---|---|
| `debugging/face_to_plotter_debug.ipynb` | 모터 점검부터 그리기까지 단계별 노트북 |
| `model/face_detection_yunet_2023mar.onnx` | 얼굴 검출 모델 (OpenCV YuNet) |
| `board/pen_plotter_unoq/` | UNO Q 펌웨어 |

## 배선

| 부품 | 핀 |
|---|---|
| X축 28BYJ-48 (ULN2003) | 8, 9, 10, 11 |
| Y축 28BYJ-48 (ULN2003) | 4, 5, 6, 7 |
| 펜 SG90 서보 | D3 |

## 실행 방법

1. `pip install pyserial opencv-python matplotlib ipywidgets`
2. UNO Q에 `pen_plotter_unoq.ino` 업로드
3. 노트북에서 `PORT`와 `CAMERA_INDEX`를 환경에 맞게 수정
4. 연결(0) → 원점 맞추기(1) → 얼굴 촬영(C0~C2) → 윤곽 추출(3) → 미리보기(4) → G-code 저장(5) → 그리기(6)
