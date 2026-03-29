
import sys
import os
import matplotlib.pyplot as plt

# Add tools directory to path
sys.path.append(os.path.join(os.path.dirname(__file__), 'tools'))

from physics_emulator import PhysicsEmulator
from mock_arduino import MockArduino, A0, A1, OUTPUT

# Standardized constants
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

def collect_efficiency_data(emulator, bypass_pwm):
    emulator.set_bypass_pwm(bypass_pwm)
    pwm_values = []
    efficiencies = []

    for pwmValue in range(0, MAX_PWM + 1, 500):
        emulator.set_boost_pwm(pwmValue)
        v_in, v_out = emulator.get_input_voltage()

        inputCurrent = (SUPPLY_VOLTAGE - v_in) / RESISTOR_VALUE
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
    plt.figure(figsize=(10, 6))

    for i_true in currents:
        emulator = PhysicsEmulator(unknown_current=i_true)
        # No bypass case
        pwm, eff = collect_efficiency_data(emulator, 0)
        plt.plot(pwm, eff, label=f'Unknown Current {i_true}A (No Bypass)')

    plt.axvline(x=0, color='k', linestyle='--')
    plt.title('Core Saturation Effect on Efficiency')
    plt.xlabel('PWM Duty Cycle')
    plt.ylabel('Efficiency (%)')
    plt.legend()
    plt.grid(True)
    plt.savefig('saturation_graph.png')
    print("Graph saved as saturation_graph.png")

if __name__ == "__main__":
    generate_graphs()
