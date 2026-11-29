# STM32 Basics | Standalone peripheral examples

We provide four standalone STM32 training projects: UART, PWM, Encoder, and Timer. These demonstrate peripheral programming; they are not LSR3 vehicle firmware and must not be flashed to the vehicle without adapting the device and pin configuration. Open each `USER/*.uvprojx` with Keil MDK. Check the selected device, clock, startup file and GPIO assignments before building or connecting hardware. The source snapshots have not been compiled or tested in this release.

- UART: serial transmission and receive handling.
- PWM: timer-generated pulse-width modulation.
- Encoder: timer quadrature counting and periodic sampling.
- Timer: periodic timer interrupt.

For vehicle-specific resources, see [LSR3 Tracked](../../Products/LSR3-Tracked/README.md). These examples can be reused for other STM32 projects after checking the target hardware. See [third-party notices](../../THIRD_PARTY_NOTICES.md).

For official STM32 and Keil tools, see [development tool links](Tool_and_Datasheet_Links.md).
