
// define the pins and constants
#define PWM_PIN 9 // PWM pin for the boost converter
#define BYPASS_PIN 10 // PWM pin for the bypass MOSFET
#define INPUT_PIN A0 // analog input pin for the coil voltage drop
#define OUTPUT_PIN A1 // analog input pin for the output voltage divider
#define SUPPLY_VOLTAGE 5.0 // supply voltage in volts
#define INPUT_RESISTOR 0.1 // input resistor in ohms (adjusted)
#define OUTPUT_RESISTOR 200.0 // output resistor in ohms
#define VOLTAGE_DIVIDER_RATIO 0.1 // ratio of the voltage divider (adjusted for higher voltages)
#define CORE_AREA 0.0001 // cross section area of the core in square meters
#define WIRE_LOOPS 100 // number of wire loops around the core
#define MAX_PWM 65535 // maximum value for 16-bit PWM

// initialize the variables
float inputCurrent; // input current in amps
float outputVoltage; // output voltage in volts
float outputPower; // output power in watts
float efficiency; // efficiency of the dc-dc converter
float intrinsicSatNI; // intrinsic saturation NI of the core
float apparentSatNI; // apparent saturation NI with unknown current
float unknownCurrent; // unknown current in the additional winding in amps

// initialize the 16-bit PWM functions
void setup() {
  Serial.begin(9600);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(BYPASS_PIN, OUTPUT);
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11); // set fast PWM mode and non-inverting mode
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10); // set fast PWM mode and no prescaler
  ICR1 = MAX_PWM; // set the top value for 16-bit PWM
}

// main loop
void loop() {
  // Step 1: Measure intrinsic saturation with bypass fully enabled (minimize unknown current influence)
  OCR1B = MAX_PWM;
  delay(100);
  intrinsicSatNI = measureSaturationNI();
  Serial.print("Intrinsic Saturation (NI): ");
  Serial.println(intrinsicSatNI);
  
  // Step 2: Measure apparent saturation with bypass disabled (unknown current at max influence)
  OCR1B = 0;
  delay(100);
  apparentSatNI = measureSaturationNI();
  Serial.print("Apparent Saturation (NI): ");
  Serial.println(apparentSatNI);
  
  // Step 3: Calculate unknown current
  // total_ni_sat = boost_ni_sat + unknown_current * wire_loops
  // intrinsicSatNI = boost_ni_sat (at bypass MAX)
  // apparentSatNI = boost_ni_sat (at bypass 0)
  // So unknown_current * wire_loops = intrinsicSatNI - apparentSatNI
  unknownCurrent = (intrinsicSatNI - apparentSatNI) / WIRE_LOOPS;
  if (unknownCurrent < 0) unknownCurrent = 0;

  Serial.print("Unknown current: ");
  Serial.print(unknownCurrent);
  Serial.println(" A");
  
  delay(2000);
}

// measure saturation point in NI
float measureSaturationNI() {
  float maxEfficiency = 0.0;
  float maxEffNI = 0.0;
  float currentNI;
  
  // Sweep PWM values to find the saturation point
  for (int pwmValue = 0; pwmValue <= MAX_PWM; pwmValue += 100) {
    OCR1A = pwmValue;
    delay(10);
    
    // read the input and output voltages
    float inputVoltage = analogRead(INPUT_PIN) * (SUPPLY_VOLTAGE / 1023.0);
    float outputV_measured = analogRead(OUTPUT_PIN) * (SUPPLY_VOLTAGE / 1023.0);
    outputVoltage = outputV_measured / VOLTAGE_DIVIDER_RATIO;
    
    // calculate input current and efficiency
    inputCurrent = (SUPPLY_VOLTAGE - inputVoltage) / INPUT_RESISTOR;
    if (inputCurrent > 0.01) {
      outputPower = outputVoltage * outputVoltage / OUTPUT_RESISTOR;
      efficiency = (outputPower / (inputCurrent * SUPPLY_VOLTAGE)) * 100.0;
    } else {
      efficiency = 0.0;
    }
    
    currentNI = inputCurrent * WIRE_LOOPS;
    
    if (efficiency > maxEfficiency) {
      maxEfficiency = efficiency;
      maxEffNI = currentNI;
    }
    
    // detect saturation by looking for a significant drop in efficiency
    if (maxEfficiency > 10.0 && efficiency < maxEfficiency * 0.8) {
      return maxEffNI;
    }
  }
  return maxEffNI;
}
