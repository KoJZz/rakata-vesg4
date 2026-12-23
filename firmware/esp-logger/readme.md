# ESP32 VESC Dual Logger

A lightweight ESP32-based data logger for VESC motor controllers, designed to capture both continuous telemetry and high-speed FOC burst samples directly to a microSD card for post-processing and analysis.

## Overview

Rather than relying on external analog sensors, this logger extracts data directly from the **built-in VESC UART protocol**. By framing, verifying (CRC-16), and unpacking standard VESC packets over UART2 (`115200 bps`), the ESP32 converts raw motor controller states into structured, semicolon-delimited CSV files ready for processing in tools like MATLAB, Python, or Excel.

## Key Features

- **VESC Protocol Extraction:** Sends native commands (`COMM_GET_VALUES` and `COMM_SAMPLE_PRINT`), validates packets with CRC-16, and unpacks scaled telemetry and 3-phase FOC measurements.
- **Dual Logging Modes:**
  - **Telemetry (`telemetry-N.csv`):** Non-blocking 20 Hz logging of RPM, duty cycle, currents, input voltage, MOSFET/motor temperatures, $I_d$ / $I_q$, and $V_d$ / $V_q$.
  - **FOC Burst Sampling (`log-N.csv`):** Duty-cycle hysteresis trigger (arm `> 0.50`, disarm `< 0.48`) capturing up to 5 bursts of 2,000 samples (3-phase currents/voltages, total current, $V_{\text{zero}}$, and phase angle).
- **Wi-Fi Web Dashboard:** Starts an access point (`VESC_Logger_AP`) allowing start/stop logging sessions, download CSV logs, and delete old files via browser.
