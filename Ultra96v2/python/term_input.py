# -*- coding: utf-8 -*-
"""
Jupyter 터미널 / SSH 에서 Enter 없이 한 글자씩 키를 받는 유틸.

ipywidgets 의 Text.observe 를 대체합니다.
`keyboard` 모듈과 달리 /dev/input 을 읽지 않으므로
  - 보드에 키보드를 꽂을 필요가 없고 (노트북 키보드로 조작)
  - sudo 가 필요 없습니다.

중요: tty.setraw() 가 아니라 tty.setcbreak() 를 씁니다.
      setraw 는 ISIG 를 꺼서 Ctrl+C 가 그냥 '\\x03' 문자로 들어오고
      KeyboardInterrupt 가 발생하지 않습니다. 드로잉 중 Interrupt 가
      안 걸리면 펜을 못 올리므로 위험합니다.
"""

import select
import sys
import termios
import tty


class RawTerminal:
    """
    with RawTerminal() as term:
        while True:
            k = term.getch(timeout=0.05)   # None 이면 입력 없음
            ...

    __exit__ 에서 termios 설정을 반드시 복원합니다.
    복원하지 않으면 프로그램 종료 후 터미널이 에코 없는 상태로 남습니다
    (그 경우 `reset` 명령으로 복구).
    """

    def __init__(self, stream=None):
        self.stream = stream if stream is not None else sys.stdin
        self.fd = None
        self._saved = None
        self.interactive = False

    # ----------------------------------------------------------------
    def __enter__(self):
        try:
            if not self.stream.isatty():
                print("[경고] 표준입력이 터미널이 아닙니다. "
                      "실시간 키 입력이 동작하지 않습니다.")
                return self
            self.fd = self.stream.fileno()
            self._saved = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)      # ICANON/ECHO 만 끔 -> ISIG 유지
            self.interactive = True
        except (termios.error, ValueError, OSError) as e:
            print(f"[경고] raw 모드 진입 실패({e}). Enter 입력 방식으로 동작합니다.")
        return self

    def __exit__(self, exc_type, exc, tb):
        self.restore()
        return False        # 예외는 그대로 위로 올림

    def restore(self):
        if self._saved is not None and self.fd is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self._saved)
            except (termios.error, OSError):
                pass
            self._saved = None
            self.interactive = False

    # ----------------------------------------------------------------
    def kbhit(self, timeout=0.0):
        """timeout 초 안에 읽을 입력이 있으면 True (논블로킹 폴링)."""
        try:
            return bool(select.select([self.stream], [], [], timeout)[0])
        except (OSError, ValueError):
            return False

    def getch(self, timeout=None):
        """
        한 글자를 반환. 입력이 없으면 None.
          timeout=None : 입력이 올 때까지 블로킹
          timeout=0.05 : 50ms 만 기다리고 없으면 None
                         (카메라 프레임을 돌리면서 키를 감시할 때)

        방향키 등 ESC 시퀀스는 통째로 버리고 None 을 반환합니다.
        """
        if timeout is not None and not self.kbhit(timeout):
            return None
        ch = self.stream.read(1)
        if not ch:
            return None
        if ch == "\x1b":                 # ESC 시퀀스 → 남은 바이트 폐기
            while self.kbhit(0.002):
                self.stream.read(1)
            return None
        return ch

    def flush(self):
        """버퍼에 쌓인 키를 모두 버립니다 (모드 전환 직후 오작동 방지)."""
        while self.kbhit(0):
            try:
                self.stream.read(1)
            except (OSError, ValueError):
                break


# --------------------------------------------------------------------
def is_enter(ch):
    return ch in ("\r", "\n")


def confirm(prompt, default=False):
    """
    raw 모드 밖에서 쓰는 y/N 확인. Enter 로 기본값 선택.
    (드로잉 시작 직전처럼 되돌릴 수 없는 동작 앞에서만 사용)
    """
    suffix = "[Y/n]" if default else "[y/N]"
    try:
        ans = input(f"{prompt} {suffix}: ").strip().lower()
    except EOFError:
        return default
    if not ans:
        return default
    return ans in ("y", "yes")
