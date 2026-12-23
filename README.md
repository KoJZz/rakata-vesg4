# 3-Phase BLDC Motor Controller (Urban EV Adaptation)

Hardware adaptation and benchtop validation of an open-source **VESC based** 3-phase BLDC motor controller tailored for a student energy-efficient **Urban Concept Electric Vehicle** research team (**Tim RAKATA ITB**).

> **Scope & Confidentiality Notice:** Raw KiCad schematics, PCB layout/Gerber files, and competition-specific BOMs are intentionally omitted from this repository. Only a high-level functional architecture, design trade-off notes, and supporting test/logging tools are published here.

---

## System Architecture

![BLDC Controller System Block Diagram](docs/bldc_controller_block_diagram.png)

* **MCU & Firmware:** STM32F4xx running adapted VESC-based firmware with 6× complementary PWM outputs and multi-channel ADC feedback.
* **Gate Drive & Sensing:** DRV 3-phase gate driver with integrated buck regulator (5 V rail), hardware fault/over-current protection, integrated dual current-sense amplifiers, and 2-leg low-side shunt sensing.
* **Power Stage & Filtering:** 3-phase MOSFET half-bridge with gate series resistors, pulldown protection, electrolytic bulk + HV ceramic DC-link decoupling bank, and 3-phase voltage dividers for phase/Back-EMF sensing.
* **Comms & Instrumentation:** USB for configuration, CAN transceiver for vehicle bus expansion, Hall/motor-NTC RC input filters, and headers (UART/SPI/I2C/ADC) used to interface an external ESP32 data logger.

---

## Engineering Challenges & Design Trade-Offs (Student EV Context)

Adapting a compact open-source skateboard/light-EV ESC architecture for a student-built Urban EV required balancing **performance, cost, local component availability, and reliability** rather than simply oversizing every stage:

1. **Cost & Component Sourcing Constraints:**  
   Working within a student team budget meant keeping the core ecosystem and sourcing locally available passive/power components where possible. Trade-offs were made around capacitor bank sizing, connector choices, and MOSFET voltage/current headroom so replacement boards remain affordable to fabricate and repair during testing seasons.
2. **Mixed-Signal Noise & Grounding Layout:**  
   Placing a sensitive microcontroller and low-level ADC lines (current-sense outputs, phase dividers, Hall inputs) next to a high-current switching inverter introduced noise risks. To mitigate this, the redesign emphasized proper grounding, routing dual-shunt Kelvin paths cleanly, shortening high-*di/dt* gate-drive and DC-link loops, and placing RC low-pass filters on Hall and thermistor lines—validated by reviewing open-source reference layouts with senior peers and team mentors.
3. **Thermal Management & Packaging:**  
   Urban EV stop-and-go efficiency runs generate sustained heat under compact enclosure limits. Attention was paid to copper pour area, thermal vias, low-side shunt placement, and monitoring board/motor temperatures via NTC thermistors while keeping fabrication compatible with standard multi-layer PCB services.
4. **Bench Testing, Protection & Maintainability:**  
   Before vehicle deployment, controllers were verified progressively on a benchtop setup using shunt current sensing and resistive load banks to characterize switching behavior, efficiency, and thermal drift. Retaining modular headers (SWD, USB, CAN, AUX) simplifies post-failure debugging and swapping units quickly at competition.

---

## Repository Contents

* `docs/` — System block diagram and documentation.
* `firmware/esp32_data_logger/` — External ESP32-based embedded data logger for recording operating data during track tests
---

## Validation Highlights *(Update Before Sharing)*

| Item | Notes / Target Metric |
| :--- | :--- |
| **Platform** | Urban Concept EV Drivetrain (`13s Battery`) |
| **Efficiency Milestone** | Contributed to `200 km/kWh` car efficiency milestone |
| **Test Bench Setup** | Shunt current sensing + resistive load bank + oscilloscope & multimeter |
| **Data Logging** | External ESP32 logger recording `[V_bus, I_bus, RPM, Phase Current, etc]` |


---

## Attribution

This project builds upon the open-source **VESC** ecosystem created by Benjamin Vedder and contributors. Architectural adaptations, test instrumentation, and system integration documentation were developed for student engineering education and research purposes.
