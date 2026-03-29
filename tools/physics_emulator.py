
class PhysicsEmulator:
    def __init__(self, unknown_current=1.0):
        self.supply_voltage = 5.0
        self.input_resistor = 0.01
        self.output_resistor = 100.0
        self.wire_loops = 100
        self.sat_ni_threshold = 50.0

        self.unknown_current = unknown_current
        self.bypass_pwm = 0.0
        self.boost_pwm = 0.0

    def get_input_voltage(self):
        # Explicit values
        boost_pwm_val = self.boost_pwm
        bypass_pwm_val = self.bypass_pwm

        duty_cycle = boost_pwm_val / 65535.0
        bypass_fraction = bypass_pwm_val / 65535.0

        boost_ni = duty_cycle * 200.0 # 200 max NI
        effective_unknown_ni = (self.unknown_current * (1.0 - bypass_fraction)) * self.wire_loops

        total_ni = boost_ni + effective_unknown_ni

        if total_ni < self.sat_ni_threshold:
            efficiency = 0.9
        else:
            efficiency = 0.1

        boost_coil_current = boost_ni / self.wire_loops
        v_in = self.supply_voltage - boost_coil_current * self.input_resistor
        output_power = efficiency * (self.supply_voltage * boost_coil_current)
        output_voltage = (output_power * self.output_resistor)**0.5

        return v_in, output_voltage

    def set_boost_pwm(self, pwm):
        self.boost_pwm = float(pwm)

    def set_bypass_pwm(self, pwm):
        self.bypass_pwm = float(pwm)

    def read_a0(self):
        v_in, _ = self.get_input_voltage()
        return int(max(0, min(v_in, 5.0)) * 1023.0 / 5.0)

    def read_a1(self):
        _, v_out = self.get_input_voltage()
        return int(max(0, min(v_out * 0.05, 5.0)) * 1023.0 / 5.0)
