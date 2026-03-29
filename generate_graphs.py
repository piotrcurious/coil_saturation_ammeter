
import sys
import os
import matplotlib.pyplot as plt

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

def collect_efficiency_data(emulator, bypass_pwm, noise_level=0):
    arduino = MockArduino(emulator, noise_level=noise_level)
    pwm_values = []
    efficiencies = []

    for pwmValue in range(0, MAX_PWM + 1, 500):
        arduino.analogWrite(BYPASS_PIN, bypass_pwm)
        arduino.analogWrite(PWM_PIN, pwmValue)

        # Averaging
        v_at_coil_sum = 0
        v_out_measured_sum = 0
        num_samples = 50
        for _ in range(num_samples):
            v_at_coil_sum += arduino.analogRead(CURRENT_PIN)
            v_out_measured_sum += arduino.analogRead(VOLTAGE_PIN)

        v_at_coil = (v_at_coil_sum / num_samples / 1023.0) * SUPPLY_VOLTAGE
        v_out_measured = (v_out_measured_sum / num_samples / 1023.0) * SUPPLY_VOLTAGE
        v_out = v_out_measured / VOLTAGE_DIVIDER_RATIO

        inputCurrent = (SUPPLY_VOLTAGE - v_at_coil) / RESISTOR_VALUE
        if inputCurrent > 0.001:
            inputPower = SUPPLY_VOLTAGE * inputCurrent
            outputPower = v_out * v_out / LOAD_RESISTOR
            efficiency = (outputPower / inputPower) * 100.0
        else:
            efficiency = 0

        pwm_values.append(pwmValue)
        efficiencies.append(efficiency)

    return pwm_values, efficiencies

def generate_graphs():
    currents = [0.0, 0.1, 0.2]
    noise_levels = [0, 5]

    plt.figure(figsize=(12, 8))

    for noise in noise_levels:
        for i_true in currents:
            emulator = PhysicsEmulator(unknown_current=i_true)
            # No bypass case
            pwm, eff = collect_efficiency_data(emulator, 0, noise_level=noise)
            ls = '-' if noise == 0 else '--'
            plt.plot(pwm, eff, label=f'Current {i_true}A, Noise {noise}', linestyle=ls)

    plt.title('Core Saturation Effect on Efficiency (with Noise)')
    plt.xlabel('PWM Duty Cycle')
    plt.ylabel('Efficiency (%)')
    plt.legend()
    plt.grid(True)
    plt.savefig('saturation_graph_detailed.png')
    print("Graph saved as saturation_graph_detailed.png")

if __name__ == "__main__":
    generate_graphs()
