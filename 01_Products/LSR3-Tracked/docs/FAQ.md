# Frequently asked questions

**Which version should I choose?** Standard uses a simpler rigid tracked chassis. Premium uses spring-supported suspension links and multiple idlers. Check the mechanical guides and current product configuration before choosing.

**Can I use my own controller?** Yes, as an integration project: review motor, encoder, power and logic-level requirements. The documented controller uses STM32F103-class hardware. A replacement controller needs its own motor driver and firmware.

**Can I connect a Raspberry Pi or Jetson?** A host can be integrated using a compatible serial interface and the reference command parser. Verify voltage levels, physical connector and actual protocol on your unit. We do not claim a ready-made ROS/ROS 2 driver.

**Is the firmware available?** We provide the reference Keil source project for the documented controller revision. It is intended as a development reference; build and hardware validation are required.

**Are CAD models available?** This package does not include CAD or a dimensioned mechanical drawing. Contact us with mounting requirements if you need a specific measurement.

**Are every sensor and accessory included?** No. The available modes describe firmware capabilities, not package contents. Refer to your purchased configuration.

**How can I start safely?** Follow the [quick start](Quick_Start.md) and test with tracks raised. Keep a physical power disconnect accessible.
