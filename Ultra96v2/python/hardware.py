# -*- coding: utf-8 -*-
"""
dpu.bit 로드 + AxiGPIO 핸들 확보.

비트스트림은 프로세스당 한 번만 로드합니다. DPU 러너와 스테퍼/서보 GPIO가
같은 오버레이에서 나오므로, 여기서 만든 핸들을 main.py 가 각 컨트롤러에
주입(inject)합니다. (전역 변수 대신 명시적 전달)

LED 는 스테퍼와 같은 axi_gpio_0 의 channel2 를 씁니다. 같은 IP 에 대해
AxiGPIO() 를 두 번 만들지 않도록 객체 하나를 재사용합니다.
"""

import config as C


class Hardware:
    """오버레이 + GPIO 핸들 묶음."""

    def __init__(self, overlay, stepper_gpio, servo_gpio, dpu=None,
                 led_gpio=None):
        self.overlay = overlay
        self.stepper_gpio = stepper_gpio
        self.servo_gpio = servo_gpio
        self.dpu = dpu              # load_model=False 면 None
        self.led_gpio = led_gpio    # LED 가 없는 비트스트림이면 None

    # -----------------------------------------------------------------
    def set_led(self, on):
        """LED 점등/소등. LED 가 없으면 조용히 무시합니다."""
        if self.led_gpio is None:
            return
        try:
            self.led_gpio[getattr(C, "LED_BIT", 0)].write(1 if on else 0)
        except Exception:
            pass


def init(bit_path=None, xmodel_path=None, load_model=True, verbose=True):
    """
    Args:
        load_model: False 면 xmodel 로드를 건너뜁니다.
                    원점 잡기(--home)처럼 DPU 추론이 필요 없을 때 빠릅니다.
                    이 경우 Hardware.dpu 는 None 입니다.
    Returns:
        Hardware
    """
    # pynq 는 보드에서만 import 되므로 함수 안에서 늦게 부릅니다.
    # (PC에서 다른 모듈만 문법 검사할 때 죽지 않도록)
    from pynq.lib import AxiGPIO
    from pynq_dpu import DpuOverlay

    bit_path = bit_path or C.BIT_PATH
    xmodel_path = xmodel_path or C.XMODEL_PATH

    if verbose:
        print(f"[초기화] 비트스트림 로드: {bit_path}")
    overlay = DpuOverlay(bit_path)

    # ---- IP 존재 확인 (오버레이 잘못 잡으면 여기서 바로 실패) ----
    ips = list(overlay.ip_dict.keys())
    for need in (C.IP_STEPPER, C.IP_SERVO):
        if need not in ips:
            raise RuntimeError(
                f"{need} 가 비트스트림에 없습니다.\n"
                f"  현재 IP: {ips}\n"
                f"  {bit_path} 경로가 맞는지 확인하세요."
            )
    has_dpu = any("DPU" in k.upper() for k in ips)
    if load_model and not has_dpu:
        raise RuntimeError(f"DPU IP 가 없습니다. 현재 IP: {ips}")

    if verbose:
        print(f"[초기화] IP: {', '.join(ips)}")

    # ---- 모델 ----
    dpu = None
    if load_model:
        if verbose:
            print(f"[초기화] 모델 로드: {xmodel_path}")
        overlay.load_model(xmodel_path)
        dpu = overlay.runner

    # ---- 스테퍼 GPIO (8bit: X=bit0~3, Y=bit4~7) ----
    #   같은 IP 의 channel2 를 LED 로 쓰므로 AxiGPIO 객체를 남겨둡니다.
    _stepper_ip = AxiGPIO(overlay.ip_dict[C.IP_STEPPER])
    stepper_gpio = _stepper_ip.channel1
    stepper_gpio.setdirection("out")
    stepper_gpio.setlength(8)
    stepper_gpio.write(0x00, 0xFF)          # 모든 코일 OFF

    # ---- 서보 GPIO (21bit: [19:0]=duty, [20]=valid) ----
    servo_gpio = AxiGPIO(overlay.ip_dict[C.IP_SERVO]).channel1
    servo_gpio.setdirection("out")
    servo_gpio.setlength(21)
    servo_gpio.write(0, 0x1FFFFF)

    # ---- LED (얼굴 검출 표시) ----
    #   IP_LED 가 없거나 채널이 없으면 LED 기능만 끄고 나머지는 그대로 갑니다.
    led_gpio = None
    led_ip_name = getattr(C, "IP_LED", None)
    if led_ip_name:
        try:
            if led_ip_name not in ips:
                raise RuntimeError(f"{led_ip_name} 가 비트스트림에 없습니다")
            ip_obj = (_stepper_ip if led_ip_name == C.IP_STEPPER
                      else AxiGPIO(overlay.ip_dict[led_ip_name]))
            led_gpio = getattr(ip_obj, getattr(C, "LED_CHANNEL", "channel2"))
            led_gpio[getattr(C, "LED_BIT", 0)].write(0)     # 시작은 소등
            if verbose:
                print(f"[초기화] LED: {led_ip_name}."
                      f"{getattr(C, 'LED_CHANNEL', 'channel2')}"
                      f"[{getattr(C, 'LED_BIT', 0)}]")
        except Exception as e:
            print(f"[초기화] LED 비활성화 ({e})")
            led_gpio = None

    if verbose:
        print("[초기화] GPIO 준비 완료\n" + C.summary() + "\n")

    return Hardware(overlay, stepper_gpio, servo_gpio, dpu, led_gpio)
