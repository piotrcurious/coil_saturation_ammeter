
// define the pins and constants
#define PWM_PIN 9 // PWM pin for the boost converter
#define BYPASS_PIN 10 // PWM pin for the bypass MOSFET
#define VOLTAGE_PIN A0 // analog pin for the output voltage divider
#define CURRENT_PIN A1 // analog pin for the input current resistor
#define SUPPLY_VOLTAGE 5.0 // supply voltage in volts
#define RESISTOR_VALUE 0.1 // input current resistor value in ohms
#define VOLTAGE_DIVIDER_RATIO 0.1 // output voltage divider ratio
#define CORE_AREA 0.0001 // core cross section area in square meters
#define WIRE_LOOPS 100 // number of wire loops around the core
#define PWM_MAX 65535 // maximum value for 16-bit PWM

// Function prototypes
float measure_saturation_ni();

// setup function
void setup() {
  Serial.begin(9600);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(BYPASS_PIN, OUTPUT);
  
  // Timer1 for 16-bit PWM on pins 9 and 10
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
  ICR1 = PWM_MAX;
}

// loop function
void loop() {
  // Step 1: Measure intrinsic saturation (minimal unknown current influence)
  OCR1B = PWM_MAX; // Highest bypass
  delay(100);
  float intrinsicNI = measure_saturation_ni();

  // Step 2: Measure apparent saturation (maximal unknown current influence)
  OCR1B = 0; // Lowest bypass
  delay(100);
  float apparentNI = measure_saturation_ni();

  // Step 3: Calculate current
  float unknown_current = (intrinsicNI - apparentNI) / WIRE_LOOPS;
  if (unknown_current < 0) unknown_current = 0;
  
  Serial.print("Unknown current: ");
  Serial.print(unknown_current);
  Serial.println(" A");
  
  delay(2000);
}

float measure_saturation_ni() {
  float maxEfficiency = 0.0;
  float maxEffNI = 0.0;

  for (uint32_t pwm = 0; pwm <= PWM_MAX; pwm += 100) {
    OCR1A = pwm;
    delay(10);

    float v_at_coil = analogRead(CURRENT_PIN) * (SUPPLY_VOLTAGE / 1023.0);
    float v_out_measured = analogRead(VOLTAGE_PIN) * (SUPPLY_VOLTAGE / 1023.0);
    float v_out = v_out_measured / VOLTAGE_DIVIDER_RATIO;

    float input_current = (SUPPLY_VOLTAGE - v_at_coil) / RESISTOR_VALUE;
    float currentNI = input_current * WIRE_LOOPS;

    if (input_current > 0.01) {
      float input_power = SUPPLY_VOLTAGE * input_current;
      float output_power = v_out * v_out / 200.0; // Assuming 200 ohm load
      float efficiency = (output_power / input_power) * 100.0;

      if (efficiency > maxEfficiency) {
        maxEfficiency = efficiency;
        maxEffNI = currentNI;
      }

      if (maxEfficiency > 10.0 && efficiency < maxEfficiency * 0.8) {
        return maxEffNI;
      }
    }
  }
  return maxEffNI;
}
