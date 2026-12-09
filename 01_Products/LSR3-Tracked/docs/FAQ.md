# Frequently asked questions

**Which mechanical files should I use?** Match your chassis to the [Standard or Premium assembly guide and CAD model](../README.md#standard-and-premium-configurations) before assembly or mechanical integration.

**Can I use my own controller?** Yes, as an integration project: review motor, encoder, power and logic-level requirements. The documented controller uses STM32F103-class hardware. A replacement controller needs its own motor driver and firmware.

**Can I connect a Raspberry Pi or Jetson?** A host can be integrated using a compatible serial interface and the reference command parser. Verify voltage levels, physical connector and actual protocol on your unit. We do not claim a ready-made ROS/ROS 2 driver.

**Is the firmware available?** We provide the reference Keil source project for the documented controller revision. It is intended as a development reference; build and hardware validation are required.

**Are CAD models available?** [Standard and Premium STEP models](../mechanical/cad-models/README.md) are available. Verify dimensions and clearances against your hardware before fabrication.

**How can I start safely?** Follow the [quick start](Quick_Start.md) and test with tracks raised. Keep a physical power disconnect accessible.
