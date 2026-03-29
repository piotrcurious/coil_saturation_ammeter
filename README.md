# Coil Saturation Ammeter

Arduino-based ammeter that measures DC current by detecting the magnetic core saturation point of a DC-DC boost converter.

## Principle of Operation

The ammeter works by measuring the efficiency of a boost converter built around the core being tested. As the current through the core increases (both from the boost coil itself and an external "unknown" DC current), the core eventually reaches magnetic saturation. When saturation occurs, the inductor's efficiency drops significantly.

By comparing two measurements, the ammeter can isolate the unknown current:
1.  **Intrinsic Saturation**: Measured with the unknown current bypassed (using the MOSFET bypass pin), representing the core's natural saturation limit.
2.  **Apparent Saturation**: Measured with the unknown current influencing the core, causing it to appear to saturate "earlier" (at a lower boost current).

The difference between these two points (in Ampere-turns) is directly proportional to the unknown DC current.

## Code Files

*   `ammeter.ino`: Main Arduino firmware implementing the saturation-based measurement logic.
*   `binary_search_ammeter.ino`: Alternative implementation (optimized for accuracy).

## Simulation & Testing

A Python-based physics emulator and mock Arduino environment are provided to test the firmware logic without hardware.

### Running the Simulation

1.  Ensure Python 3 is installed.
2.  Run `python3 test_ammeter.py` to see the calculated vs. true currents.
3.  Run `python3 generate_graphs.py` to generate an efficiency/saturation visualization (`saturation_graph.png`).

### Test Results

Simulation results for various unknown current levels:

```
--- Simulation for unknown current: 0.1 A ---
  Calculated: 0.1001 A
  True: 0.1 A

--- Simulation for unknown current: 0.2 A ---
  Calculated: 0.1999 A
  True: 0.2 A

--- Simulation for unknown current: 0.0 A ---
  Calculated: 0.0000 A
  True: 0.0 A
```

### Saturation Graph

The generated graph `saturation_graph.png` shows how the efficiency of the converter drops at different PWM duty cycles depending on the bias current (unknown current) present in the core.

## Hardware Setup (Assumed)

*   **PWM_PIN (9)**: Drives the boost converter MOSFET.
*   **BYPASS_PIN (10)**: Controls the MOSFET bypassing the unknown current winding.
*   **VOLTAGE_PIN (A0)**: Measures boost output voltage via a voltage divider.
*   **CURRENT_PIN (A1)**: Measures input current via a series resistor.
*   **SUPPLY_VOLTAGE**: 5.0V.
*   **RESISTOR_VALUE**: 0.1 - 1.0 Ohm (depending on expected currents).
