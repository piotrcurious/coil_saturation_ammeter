
import time
import random

class MockArduino:
    def __init__(self, emulator, noise_level=2):
        self.emulator = emulator
        self.pins = {9: 0, 10: 0}
        self.analog_pins = {0: 0, 1: 0}
        self.noise_level = noise_level # in ADC units

    def analogRead(self, pin):
        if pin == 0:
            val = self.emulator.read_a0()
        elif pin == 1:
            val = self.emulator.read_a1()
        else:
            val = 0

        # Add quantization noise
        noise = random.randint(-self.noise_level, self.noise_level)
        return max(0, min(1023, val + noise))

    def analogWrite(self, pin, value):
        if pin == 9:
            self.emulator.set_boost_pwm(value)
        elif pin == 10:
            self.emulator.set_bypass_pwm(value)
        self.pins[pin] = value

    def delay(self, ms):
        pass

    def pinMode(self, pin, mode):
        pass

    class Serial:
        @staticmethod
        def begin(baud):
            pass

        @staticmethod
        def print(val):
            print(val, end='')

        @staticmethod
        def println(val):
            print(val)

    Serial = Serial()

def _bv(bit):
    return 1 << bit

# Arduino constants
OUTPUT = 1
INPUT = 0
A0 = 0
A1 = 1
WGM11 = 1
COM1A1 = 7
COM1B1 = 5
WGM13 = 4
WGM12 = 3
CS10 = 0
