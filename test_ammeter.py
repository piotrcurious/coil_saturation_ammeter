
import sys
import os

# Add tools directory to path
sys.path.append(os.path.join(os.path.dirname(__file__), 'tools'))

from physics_emulator import PhysicsEmulator
from mock_arduino import MockArduino, A0, A1, OUTPUT

# Standardized constants matching .ino files
PWM_PIN = 9
BYPASS_PIN = 10
VOLTAGE_PIN = A0
CURRENT_PIN = A1
SUPPLY_VOLTAGE = 5.0
RESISTOR_VALUE = 0.1
LOAD_RESISTOR = 200.0
VOLTAGE_DIVIDER_RATIO = 0.1
WIRE_LOOPS = 100
MAX_PWM = 65535

class AmmeterSimulation:
    def __init__(self, emulator, noise_level=2):
        self.arduino = MockArduino(emulator, noise_level=noise_level)
        self.intrinsicSatNI = 0.0
        self.apparentSatNI = 0.0
        self.unknownCurrent = 0.0

    def setup(self):
        self.arduino.pinMode(PWM_PIN, OUTPUT)
        self.arduino.pinMode(BYPASS_PIN, OUTPUT)

    def measure_saturation_ni(self, debug=False):
        maxEfficiency = 0.0
        maxEffNI = 0.0

        efficiencies = []
        nis = []
        # Sample PWM more densely
        for pwmValue in range(0, MAX_PWM + 1, 100):
            self.arduino.analogWrite(PWM_PIN, pwmValue)

            # Using analogRead interface with averaging
            v_at_coil_sum = 0
            v_out_measured_sum = 0
            num_samples = 100
            for _ in range(num_samples):
                v_at_coil_sum += self.arduino.analogRead(CURRENT_PIN)
                v_out_measured_sum += self.arduino.analogRead(VOLTAGE_PIN)

            v_at_coil = (v_at_coil_sum / num_samples / 1023.0) * SUPPLY_VOLTAGE
            v_out_measured = (v_out_measured_sum / num_samples / 1023.0) * SUPPLY_VOLTAGE
            v_out = v_out_measured / VOLTAGE_DIVIDER_RATIO

            inputCurrent = (SUPPLY_VOLTAGE - v_at_coil) / RESISTOR_VALUE
            currentNI = inputCurrent * WIRE_LOOPS

            if inputCurrent > 0.01:
                inputPower = SUPPLY_VOLTAGE * inputCurrent
                outputPower = v_out * v_out / LOAD_RESISTOR
                efficiency = (outputPower / inputPower) * 100.0
            else:
                efficiency = 0

            efficiencies.append(efficiency)
            nis.append(currentNI)

            if efficiency >= maxEfficiency:
                maxEfficiency = efficiency
                maxEffNI = currentNI

        if debug: print(f"    Max Efficiency found: {maxEfficiency:.2f}% at NI {maxEffNI:.2f}")

        if maxEfficiency < 1.0:
            return 0.0

        # Scan for the drop
        for i in range(len(efficiencies)):
            if nis[i] > 10.0 and efficiencies[i] < maxEfficiency * 0.85:
                # if debug: print(f"      Drop detected at NI {nis[i]:.2f}, Eff {efficiencies[i]:.2f}%")
                return nis[i]

        return maxEffNI

    def ammeterFunction(self, debug=False):
        # OCR1B = MAX_PWM
        self.arduino.analogWrite(BYPASS_PIN, MAX_PWM)
        self.intrinsicSatNI = self.measure_saturation_ni(debug)
        if debug: print(f"  Intrinsic Saturation (NI): {self.intrinsicSatNI:.4f}")

        # OCR1B = 0
        self.arduino.analogWrite(BYPASS_PIN, 0)
        self.apparentSatNI = self.measure_saturation_ni(debug)
        if debug: print(f"  Apparent Saturation (NI): {self.apparentSatNI:.4f}")

        # Step 3: Calculate current
        self.unknownCurrent = (self.intrinsicSatNI - self.apparentSatNI) / WIRE_LOOPS
        if self.unknownCurrent < 0: self.unknownCurrent = 0

def run_sim(true_current, noise=2):
    print(f"--- Simulation (Noise Level {noise}) for current: {true_current} A ---")
    emulator = PhysicsEmulator(unknown_current=true_current)
    sim = AmmeterSimulation(emulator, noise_level=noise)
    sim.setup()
    sim.ammeterFunction(debug=True)
    print(f"Calculated: {sim.unknownCurrent:.4f} A, True: {true_current} A")

if __name__ == "__main__":
    run_sim(0.1, noise=2)
    run_sim(0.2, noise=2)
    run_sim(0.0, noise=2)
