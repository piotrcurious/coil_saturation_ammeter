# Coil Saturation Ammeter

Arduino-based ammeter that measures DC current by detecting the magnetic core saturation point of a DC-DC boost converter.

## Principle of Operation

The ammeter works by measuring the efficiency of a boost converter built around the core being tested. As the current through the core increases (both from the boost coil itself and an external "unknown" DC current), the core eventually reaches magnetic saturation. When saturation occurs, the inductor's efficiency drops significantly.

By comparing two measurements, the ammeter can isolate the unknown current:
1.  **Intrinsic Saturation**: Measured with the unknown current bypassed (using the MOSFET bypass pin), representing the core's natural saturation limit.
2.  **Apparent Saturation**: Measured with the unknown current influencing the core, causing it to appear to saturate "earlier" (at a lower boost current).

The difference between these two points (in Ampere-turns) is directly proportional to the unknown DC current.

## Key Features

- **Noise Robustness**: Uses multi-sample averaging (100 samples) to handle ADC noise and quantization errors.
- **Soft Saturation Detection**: Implements a relative efficiency drop algorithm (85% threshold) to accurately identify saturation even with non-ideal core behavior.
- **16-bit PWM**: Utilizes high-resolution PWM for precise control of the boost converter and bypass levels.

## Code Files

*   `ammeter.ino`: Main Arduino firmware with improved measurement logic and noise filtering.
*   `ammeter_debug.ino`: Equivalent implementation with additional serial debugging.

## Simulation & Testing

A Python-based physics emulator and mock Arduino environment are provided to test the firmware logic without hardware.

### Running the Simulation

1.  Ensure Python 3 and `matplotlib` are installed.
2.  Run `python3 test_ammeter.py` to see the calculated vs. true currents under noisy conditions.
3.  Run `python3 generate_graphs.py` to generate a detailed saturation visualization (`saturation_graph_detailed.png`).

### Verification Results

The algorithm has been tested with various noise levels. Below is a noise-free baseline for verification:

```
--- Simulation (Noise Level 0) for current: 0.1 A ---
  Calculated: 0.1007 A, True: 0.1 A

--- Simulation (Noise Level 0) for current: 0.2 A ---
  Calculated: 0.2014 A, True: 0.2 A

--- Simulation (Noise Level 0) for current: 0.0 A ---
  Calculated: 0.0000 A, True: 0.0 A
```

### Saturation Graph

The `saturation_graph_detailed.png` visualization demonstrates the efficiency drop as the core saturates under different bias currents and noise conditions.

## Hardware Setup (Assumed)

*   **PWM_PIN (9)**: Drives the boost converter MOSFET.
*   **BYPASS_PIN (10)**: Controls the MOSFET bypassing the unknown current winding.
*   **VOLTAGE_PIN (A0)**: Measures boost output voltage via a 10:1 voltage divider.
*   **CURRENT_PIN (A1)**: Measures coil input voltage after the series resistor.
*   **SUPPLY_VOLTAGE**: 5.0V.
*   **RESISTOR_VALUE**: 0.1 Ohm.
*   **LOAD_RESISTOR**: 200 Ohm.
