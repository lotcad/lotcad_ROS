"""Robot HAT V3 의 PCA9685(서보·모터)·ADS7830(배터리)을 /dev/i2c-N 으로 바로 다룬다.
외부 패키지 없이 돈다 — Pi 호스트와 ROS 컨테이너(--privileged) 어디서나 같은 코드.
dry=True 면 칩에 쓰지 않고 마지막 값만 기억한다(PC 에서 시험용)."""
import fcntl
import os
import time

I2C_SLAVE = 0x0703
MODE1, PRESCALE, LED0 = 0x00, 0xFE, 0x06
FREQ = 50                      # 서보와 모터가 같은 칩 — Adeept 코드도 50 Hz
PERIOD_US = 1e6 / FREQ


class I2CDev:
    def __init__(self, bus, addr):
        self.fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)

    def write(self, *data):
        os.write(self.fd, bytes(data))

    def read_reg(self, reg, n=1):
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)


class PCA9685:
    def __init__(self, bus=1, addr=0x5F, dry=False):
        self.dry = dry
        self.last = {}                          # 채널 → 마지막 OFF 틱(None = 힘 뺌)
        if dry:
            return
        self.dev = I2CDev(bus, addr)
        prescale = round(25e6 / (4096 * FREQ)) - 1
        old = self.dev.read_reg(MODE1)[0] & 0x7F
        if self.dev.read_reg(PRESCALE)[0] != prescale:   # 이미 50 Hz 면 건드리지 않는다(서보가 잠깐 놓이는 것 방지)
            self.dev.write(MODE1, (old & 0x6F) | 0x10)   # sleep
            self.dev.write(PRESCALE, prescale)
            self.dev.write(MODE1, old & 0x6F)
            time.sleep(0.005)
        self.dev.write(MODE1, (old & 0x6F) | 0xA0)       # restart + auto-increment

    def _set(self, ch, off_tick, full_off=False):
        val = None if full_off else off_tick
        if ch in self.last and self.last[ch] == val:
            return                              # 같은 값을 계속 쓰지 않는다(50 Hz 루프)
        self.last[ch] = val
        if self.dry:
            return
        if full_off:
            self.dev.write(LED0 + 4 * ch, 0, 0, 0, 0x10)
        else:
            self.dev.write(LED0 + 4 * ch, 0, 0, off_tick & 0xFF, off_tick >> 8)

    def pulse_us(self, ch, us):
        self._set(ch, max(0, min(4095, int(us / PERIOD_US * 4096))))

    def duty(self, ch, d):
        """0..1. 0 이면 완전히 끔."""
        d = max(0.0, min(1.0, d))
        if d <= 0.0:
            self._set(ch, 0, full_off=True)
        else:
            self._set(ch, min(4095, int(d * 4095)))

    def release(self, ch):
        self._set(ch, 0, full_off=True)


class ADS7830:
    def __init__(self, bus=1, addr=0x48):
        self.dev = I2CDev(bus, addr)

    def read(self, ch):
        """0..255. 단일 입력 명령 = 0x84 | (채널 순서 비트)."""
        cmd = 0x84 | ((((ch << 2) | (ch >> 1)) & 0x07) << 4)
        return self.dev.read_reg(cmd)[0]
