
import sys
import os

# Add self_created_tools to path
sys.path.append('/home/jules/self_created_tools')

from physics_emulator import PhysicsEmulator
from mock_arduino import MockArduino, A0, A1, OUTPUT

# Arduino setup
PWM_PIN = 9
BYPASS_PIN = 10
INPUT_PIN = A0
OUTPUT_PIN = A1
SUPPLY_VOLTAGE = 5.0
INPUT_RESISTOR = 0.01
OUTPUT_RESISTOR = 100.0
VOLTAGE_DIVIDER_RATIO = 0.05
WIRE_LOOPS = 100
MAX_PWM = 65535

class AmmeterSimulation:
    def __init__(self, emulator):
        self.arduino = MockArduino(emulator)
        self.intrinsicSatNI = 0.0
        self.apparentSatNI = 0.0
        self.unknownCurrent = 0.0

    def setup(self):
        self.arduino.pinMode(PWM_PIN, OUTPUT)
        self.arduino.pinMode(BYPASS_PIN, OUTPUT)

    def measure_saturation_ni(self, debug=False):
        maxEfficiency = 0.0
        maxEffNI = 0.0

        # We need to sweep PWM but efficiency might only be high at some point.
        # Let's find the max efficiency first.
        efficiencies = []
        nis = []
        for pwmValue in range(0, MAX_PWM + 1, 10):
            self.arduino.emulator.set_boost_pwm(pwmValue)
            v_in, v_out = self.arduino.emulator.get_input_voltage()

            inputCurrent = (SUPPLY_VOLTAGE - v_in) / INPUT_RESISTOR
            currentNI_measured = inputCurrent * WIRE_LOOPS

            outputPower = v_out * v_out / OUTPUT_RESISTOR
            efficiency = (outputPower / (inputCurrent * SUPPLY_VOLTAGE)) * 100.0 if inputCurrent > 0.001 else 0

            efficiencies.append(efficiency)
            nis.append(currentNI_measured)

            if efficiency >= maxEfficiency:
                maxEfficiency = efficiency
                maxEffNI = currentNI_measured

        # Now find where it drops
        if maxEfficiency < 10.0:
            return 0.0

        for i in range(len(efficiencies)):
            if nis[i] > 1.0 and efficiencies[i] < maxEfficiency * 0.5:
                # Return NI where it dropped
                return nis[i]

        return nis[-1]

    def ammeterFunction(self, debug=False):
        self.arduino.emulator.set_bypass_pwm(MAX_PWM)
        self.intrinsicSatNI = self.measure_saturation_ni(debug)
        if debug: print(f"  Intrinsic Saturation (NI): {self.intrinsicSatNI:.4f}")

        self.arduino.emulator.set_bypass_pwm(0)
        self.apparentSatNI = self.measure_saturation_ni(debug)
        if debug: print(f"  Apparent Saturation (NI): {self.apparentSatNI:.4f}")

        self.unknownCurrent = (self.intrinsicSatNI - self.apparentSatNI) / WIRE_LOOPS
        if self.unknownCurrent < 0: self.unknownCurrent = 0

def run_sim(true_current):
    print(f"--- Simulation for unknown current: {true_current} A ---")
    emulator = PhysicsEmulator(unknown_current=true_current)
    sim = AmmeterSimulation(emulator)
    sim.setup()
    sim.ammeterFunction(debug=True)
    print(f"Calculated Unknown Current: {sim.unknownCurrent:.4f} A")
    print(f"True Unknown Current: {true_current} A")

if __name__ == "__main__":
    run_sim(0.1)
    run_sim(0.2)
    run_sim(0.0)
