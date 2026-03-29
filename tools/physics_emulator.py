
class PhysicsEmulator:
    def __init__(self, unknown_current=1.0):
        self.supply_voltage = 5.0
        self.input_resistor = 0.1 # Matching Arduino code RESISTOR_VALUE
        self.output_resistor = 200.0 # Matching LOAD_RESISTOR
        self.wire_loops = 100
        self.sat_ni_threshold = 50.0 # Increased threshold

        self.unknown_current = float(unknown_current)
        self.bypass_pwm = 0.0
        self.boost_pwm = 0.0

    def get_input_voltage(self):
        # Scale boost_ni: max 2.0A -> 200 NI
        boost_coil_current = (self.boost_pwm / 65535.0) * 2.0
        boost_ni = boost_coil_current * self.wire_loops
        bypass_fraction = self.bypass_pwm / 65535.0

        effective_unknown_ni = (self.unknown_current * (1.0 - bypass_fraction)) * self.wire_loops

        total_ni = boost_ni + effective_unknown_ni

        # Soft saturation model using sigmoid-like behavior
        import math
        # We want it to be 0.9 when total_ni < threshold, and drop.
        # Adjusted for slower transition
        efficiency = 0.1 + 0.8 / (1.0 + math.exp((total_ni - self.sat_ni_threshold) * 0.5))

        v_in = self.supply_voltage - (boost_coil_current * self.input_resistor)
        # Ensure v_in is in valid range for analogRead
        v_in = max(0.1, min(v_in, 5.0))

        # Power calculation based on boost converter physics
        input_power = self.supply_voltage * boost_coil_current
        output_power = efficiency * input_power
        output_voltage = (output_power * self.output_resistor)**0.5

        return v_in, output_voltage

    def set_boost_pwm(self, pwm):
        self.boost_pwm = float(pwm)

    def set_bypass_pwm(self, pwm):
        self.bypass_pwm = float(pwm)

    def read_a0(self):
        # VOLTAGE_PIN A0 reads output voltage via divider (0.1 ratio)
        _, v_out = self.get_input_voltage()
        # Scale to match 10-bit ADC
        val = int((v_out * 0.1 / 5.0) * 1023.0)
        return val

    def read_a1(self):
        # CURRENT_PIN A1 reads voltage AFTER resistor
        v_in, _ = self.get_input_voltage()
        val = int((v_in / 5.0) * 1023.0)
        return val
