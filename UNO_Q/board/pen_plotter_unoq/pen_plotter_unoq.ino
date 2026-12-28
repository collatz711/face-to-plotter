// ============================================================
//  펜 플로터 펌웨어 (Arduino UNO Q + ULN2003 x2 + 서보)
//    X : 8, 9, 10, 11   (28BYJ-48)
//    Y : 4, 5, 6, 7     (28BYJ-48)
//    펜: D3             (SG90 서보)
//
//  [서보 떨림 대책]
//    - 부팅 직후 스텝모터 핀(4~11)을 가장 먼저 OUTPUT/LOW 로 고정
//      (핀이 떠 있으면 ULN2003 이 반쯤 켜져 GND 가 흔들리고 서보가 떨림)
//    - 서보를 움직이기 전에 XY 코일 OFF (28BYJ-48 은 기어비가 커서 위치 유지됨)
//    - 펜 업  : 천천히 올린 뒤 PEN_BACKOFF_DEG 만큼 되돌려 신호 유지
//               (목표에 못 닿아 계속 힘주며 떨고 뜨거워지는 것 방지)
//    - 펜 다운: 바로 내리고 detach (종이에 얹혀 있으니 힘 불필요, 발열 없음)
//    - 하드웨어 보강(선택): IN1~IN4 각각 10kΩ 풀다운 -> 리눅스 부팅 중에도 OFF
//
//  한 줄 = 한 명령, 명령마다 "ok" 응답 (Monitor 는 baud 무관, UART 모드는 115200)
//  (시리얼 모니터에서 쓸 때는 줄 끝을 "새 줄(Newline)"로)
//
//  [조그 / 측정용]
//    w / s   : Y + / -   (jog 스텝만큼)
//    d / a   : X + / -
//    r / f   : 펜 위 / 아래로 각도 미세조정 (기본 10도, 펜 상태는 안 바뀜)
//    e / q   : 펜 다운 / 펜 업
//    J<n>    : XY 조그 크기 설정, 스텝 (예: J256)
//    K<n>    : r/f 한 번의 각도 설정, 도 (예: K5)
//
//  [G-code — mm 단위, 절대좌표]
//    G0/G1 X Y : 직선 이동 (X/Y 동시, Bresenham)
//    G4 P<ms>  : 대기
//    G92 [X Y] : 현재 위치를 원점(또는 지정값)으로
//    G21 G90   : 무시 (ok만)
//    M300 S30  : 펜 다운 / M300 S50 : 펜 업 (unicorn 호환)
//    M18 / M84 : XY 코일 OFF
//    M114      : 현재 위치 출력 (Z = 현재 서보 각도)
//
//  [설정]
//    M92  X Y  : steps/mm
//    M208 X Y  : 최대 이동 범위 (스텝)
//    M211 S0/1 : 소프트 리밋 끔/켬
//    M301 S<n> : 펜 다운 각도 (0~180)
//    M302 S<n> : 펜 업 각도 (0~180)
//    M303 S<n> : 펜 업 속도, 스텝당 ms (0~200, 클수록 느림. 기본 25)
// ============================================================

#include <Servo.h>

// ---------- PC 통신 경로 ----------
//  1 = USB-C (Monitor, Router Bridge 경유)  <- 기본
//  0 = D0/D1 UART (Serial) + USB-TTL 변환기 (변환기를 3.3V 로 설정!)
#define USE_MONITOR 1

#if USE_MONITOR
  #include <Arduino_RouterBridge.h>
  #define COM Monitor
#else
  #define COM Serial
#endif

const int PIN_X[4] = {8, 9, 10, 11};
const int PIN_Y[4] = {4, 5, 6, 7};
const int PEN_PIN  = 3;         // 서보 신호선: D3

const byte HALF[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};

// ---------- 방향 보정: 키와 실제 방향이 반대면 -1 ----------
const int X_DIR = 1;
const int Y_DIR = -1;

// ---------- 기본값 (M92/M208/M301/M302로 덮어씀) ----------
float spmmX = 100.0;          // steps/mm 
float spmmY = 100.0;
long  xMax  = 4000;           // 최대 이동 범위 
long  yMax  = 4000;
int   penUpAngle   = 90;      // 펜 업 각도
int   penDownAngle = 40;      // 펜 다운 각도
bool  softLimits = true;

unsigned int STEP_US = 1200;  // 스텝 간격 (900 미만이면 탈조 위험)
const unsigned long IDLE_RELEASE_MS = 2000;  // 명령이 없으면 XY 코일 OFF
int PEN_STEP_MS = 25;                        // 펜 업: 스텝당 대기 ms (M303)
const int PEN_UP_STEP_DEG = 5;               // 펜 업: 한 스텝에 움직이는 각도
const unsigned int PEN_SETTLE_MS = 100;      // 펜 업: 도착 후 안정 대기
const int PEN_BACKOFF_DEG = 3;               // 펜 업: 도착 후 다운 쪽으로 되돌리는 각도 (뜨거우면 키우기)
const unsigned int PEN_DOWN_MS = 300;        // 펜 다운: 다 내려갈 때까지 대기 후 detach

long jogXY = 256;
int  jogZ  = 10;              // r/f 한 번에 바뀌는 각도

// ---------- 축 ----------
struct Axis {
  const int* pins;
  int  idx;    // 0~7 하프스텝 위상
  long pos;    // 스텝 좌표
  int  dir;
};

Axis ax = {PIN_X, 0, 0, X_DIR};
Axis ay = {PIN_Y, 0, 0, Y_DIR};

Servo pen;
int  penAngle = 90;           // 현재 서보 각도
bool penDown  = false;
bool penAttached = false;
bool xyOn     = false;
unsigned long lastActivity = 0;

void coils(Axis &a) {
  for (int i = 0; i < 4; i++) digitalWrite(a.pins[i], HALF[a.idx][i]);
}

void release(Axis &a) {
  for (int i = 0; i < 4; i++) digitalWrite(a.pins[i], LOW);
}

void stepAxis(Axis &a, int d) {          // d = +1 / -1 (논리 방향)
  a.idx = (a.idx + d * a.dir + 8) % 8;
  coils(a);
  a.pos += d;
}

// ---------- X/Y 직선 이동 (스텝 좌표) ----------
void lineTo(long tx, long ty) {
  if (softLimits) {
    tx = constrain(tx, 0L, xMax);
    ty = constrain(ty, 0L, yMax);
  }
  long dx = labs(tx - ax.pos);
  long dy = labs(ty - ay.pos);
  if (dx == 0 && dy == 0) return;

  int sx = (tx > ax.pos) ? 1 : -1;
  int sy = (ty > ay.pos) ? 1 : -1;
  long err = 0;
  xyOn = true;

  if (dx >= dy) {
    for (long i = 0; i < dx; i++) {
      stepAxis(ax, sx);
      err += dy;
      if (err >= dx) { err -= dx; stepAxis(ay, sy); }
      delayMicroseconds(STEP_US);
    }
  } else {
    for (long i = 0; i < dy; i++) {
      stepAxis(ay, sy);
      err += dx;
      if (err >= dy) { err -= dy; stepAxis(ax, sx); }
      delayMicroseconds(STEP_US);
    }
  }
}

// ---------- 펜 (서보) ----------
void releaseAll();           // 서보 움직이기 전에 XY 코일 OFF (떨림 방지)

// hold = true  : 펜 업  - 천천히 이동 -> 조금 되돌려서 신호 유지
// hold = false : 펜 다운 - 바로 이동 -> detach
void servoTo(int angle, bool hold) {
  if (xyOn) releaseAll();
  angle = constrain(angle, 0, 180);

  if (!penAttached) {        // attach 후에 write 해야 동작
    pen.attach(PEN_PIN);
    penAttached = true;
    pen.write(penAngle);
  }

  if (hold) {
    while (penAngle != angle) {                    // PEN_UP_STEP_DEG 씩 천천히
      int d = angle - penAngle;
      if (d >  PEN_UP_STEP_DEG) d =  PEN_UP_STEP_DEG;   // 목표를 넘지 않게 자름
      if (d < -PEN_UP_STEP_DEG) d = -PEN_UP_STEP_DEG;
      penAngle += d;
      pen.write(penAngle);
      delay(PEN_STEP_MS);
    }
    delay(PEN_SETTLE_MS);

    // 다운 방향으로 조금 되돌려서 버티는 힘(전류, 발열) 줄이기
    int toDown = (penDownAngle > penUpAngle) ? 1 : -1;
    penAngle = constrain(angle + toDown * PEN_BACKOFF_DEG, 0, 180);
    pen.write(penAngle);
  } else {
    penAngle = angle;                              // 바로 내리기
    pen.write(penAngle);
    delay(PEN_DOWN_MS);
    pen.detach();                                  // 신호 끊기 -> 힘 안 줌
    penAttached = false;
  }
}

void setPen(bool down) {
  if (down == penDown) return;
  servoTo(down ? penDownAngle : penUpAngle, !down);  // 업=유지, 다운=detach
  penDown = down;
}

void nudgePen(bool up) {     // r/f: 펜 상태는 그대로, 각도만 조정
  int upSign = (penUpAngle >= penDownAngle) ? 1 : -1;
  servoTo(penAngle + (up ? upSign : -upSign) * jogZ, !penDown);
}

void releaseAll() {
  release(ax); release(ay);
  xyOn = false;
}

// ---------- 파싱 ----------
bool getVal(const char* s, char key, float &out) {
  const char* p = strchr(s, key);
  if (!p) return false;
  out = atof(p + 1);
  return true;
}

void reportPos() {
  COM.print("X:");   COM.print(ax.pos);
  COM.print(" Y:");  COM.print(ay.pos);
  COM.print(" Z:");  COM.print(penAngle);
  COM.print(" PEN:"); COM.print(penDown ? 1 : 0);
  COM.print(" LIM:"); COM.print(softLimits ? 1 : 0);
  COM.print(" XMM:"); COM.print(ax.pos / spmmX, 2);
  COM.print(" YMM:"); COM.println(ay.pos / spmmY, 2);
}

void handle(char* line) {
  // 주석 제거
  char* c = strchr(line, '(');  if (c) *c = 0;
  c = strchr(line, ';');        if (c) *c = 0;
  while (*line == ' ' || *line == '\t') line++;
  int n = strlen(line);
  while (n > 0 && (line[n-1] == ' ' || line[n-1] == '\t')) line[--n] = 0;
  if (n == 0) { COM.println("ok"); return; }

  // 한 글자 조그 명령 (소문자/대문자 모두)
  if (n == 1) {
    switch (line[0]) {
      case 'w': case 'W': lineTo(ax.pos, ay.pos + jogXY); break;
      case 's': case 'S': lineTo(ax.pos, ay.pos - jogXY); break;
      case 'd': case 'D': lineTo(ax.pos + jogXY, ay.pos); break;
      case 'a': case 'A': lineTo(ax.pos - jogXY, ay.pos); break;
      case 'r': case 'R': nudgePen(true);  break;
      case 'f': case 'F': nudgePen(false); break;
      case 'e': case 'E': setPen(true);  break;
      case 'q': case 'Q': setPen(false); break;
      default: COM.println("error: unknown key"); return;
    }
    COM.println("ok");
    return;
  }

  for (int i = 0; i < n; i++) line[i] = toupper(line[i]);
  float v;

  if (line[0] == 'J') { jogXY = max(1L, atol(line + 1)); COM.println("ok"); return; }
  if (line[0] == 'K') { jogZ  = constrain(atoi(line + 1), 1, 90); COM.println("ok"); return; }

  if (line[0] == 'G') {
    int g = atoi(line + 1);
    if (g == 0 || g == 1) {
      long tx = ax.pos, ty = ay.pos;
      if (getVal(line, 'X', v)) tx = lround(v * spmmX);
      if (getVal(line, 'Y', v)) ty = lround(v * spmmY);
      lineTo(tx, ty);
    } else if (g == 4) {
      if (getVal(line, 'P', v)) delay((unsigned long)v);
    } else if (g == 92) {
      bool hx = getVal(line, 'X', v); if (hx) ax.pos = lround(v * spmmX);
      bool hy = getVal(line, 'Y', v); if (hy) ay.pos = lround(v * spmmY);
      if (!hx && !hy) { ax.pos = 0; ay.pos = 0; }
    } else if (g == 21 || g == 90) {
    } else {
      COM.println("error: unsupported G"); return;
    }
    COM.println("ok");
    return;
  }

  if (line[0] == 'M') {
    int m = atoi(line + 1);
    switch (m) {
      case 18: case 84: releaseAll(); break;
      case 92:
        if (getVal(line, 'X', v) && v > 0) spmmX = v;
        if (getVal(line, 'Y', v) && v > 0) spmmY = v;
        break;
      case 114: reportPos(); break;
      case 208:
        if (getVal(line, 'X', v)) xMax = (long)v;
        if (getVal(line, 'Y', v)) yMax = (long)v;
        break;
      case 211:
        if (getVal(line, 'S', v)) softLimits = (v != 0);
        break;
      case 300:
        if (getVal(line, 'S', v)) {
          if (v <= 40)      setPen(true);    // S30 = 다운
          else if (v < 60)  setPen(false);   // S50 = 업
          // S255(서보 끄기) 등은 무시
        }
        break;
      case 301:                              // 펜 다운 각도
        if (getVal(line, 'S', v) && v >= 0 && v <= 180) {
          penDownAngle = (int)v;
          if (penDown) servoTo(penDownAngle, false);
        }
        break;
      case 302:                              // 펜 업 각도
        if (getVal(line, 'S', v) && v >= 0 && v <= 180) {
          penUpAngle = (int)v;
          if (!penDown) servoTo(penUpAngle, true);
        }
        break;
      case 303:                              // 펜 이동 속도
        if (getVal(line, 'S', v) && v >= 0 && v <= 200) PEN_STEP_MS = (int)v;
        break;
      default:
        COM.println("error: unsupported M"); return;
    }
    COM.println("ok");
    return;
  }

  COM.println("error: unknown command");
}

// ---------- main ----------
char buf[64];
byte len = 0;

void setup() {
  // 가장 먼저: 스텝모터 드라이버 입력을 LOW 로 고정 (코일 전류 0)
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_X[i], OUTPUT); digitalWrite(PIN_X[i], LOW);
    pinMode(PIN_Y[i], OUTPUT); digitalWrite(PIN_Y[i], LOW);
  }
  xyOn = false;
  servoTo(penUpAngle, true);  // 펜 업 상태로 시작 (신호 유지)
#if USE_MONITOR
  Bridge.begin();
  Monitor.begin();
#else
  Serial.begin(115200);
#endif
  COM.println("plotter ready");
}

void loop() {
  while (COM.available()) {
    char ch = COM.read();
    if (ch == '\n' || ch == '\r') {
      if (len > 0) {
        buf[len] = 0;
        handle(buf);
        len = 0;
        lastActivity = millis();
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }

  if (xyOn && millis() - lastActivity > IDLE_RELEASE_MS) {
    releaseAll();
  }
}