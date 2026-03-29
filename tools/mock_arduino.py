
import time

class MockArduino:
    def __init__(self, emulator):
        self.emulator = emulator
        self.pins = {9: 0, 10: 0}
        self.analog_pins = {0: 0, 1: 0}
        self.serial_buffer = []

    def analogRead(self, pin):
        if pin == 0:
            return self.emulator.read_a0()
        elif pin == 1:
            return self.emulator.read_a1()
        return 0

    def analogWrite(self, pin, value):
        if pin == 9:
            self.emulator.set_boost_pwm(value)
        elif pin == 10:
            self.emulator.set_bypass_pwm(value)
        self.pins[pin] = value

    def delay(self, ms):
        # time.sleep(ms / 1000.0) # Speed up simulation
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
