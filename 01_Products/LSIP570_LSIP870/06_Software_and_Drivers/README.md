# Software and drivers

Use a Windows PC for the documented serial and Keil workflows. Download USB drivers from their developers. Match the actual USB device before installation.

| Tool / interface | Use | Access |
|---|---|---|
| WCH CH340 / CH341 USB serial driver | CH340G serial interface | [Official WCH download](https://www.wch.cn/downloads/CH341SER_EXE.html) |
| ST-LINK USB driver | Matching ST-LINK debug probe | [Official STSW-LINK009 download](https://www.st.com/en/development-tools/stsw-link009.html) |
| MiniBalance 3.5 | Compatible firmware telemetry | Use your existing installation; [monitoring steps](#pc-monitoring) |
| FlyMcu | Documented serial ISP programming | Use your existing installation; [programming steps](#firmware-programming) |

Driver installers and PC utility executables are not included in this download. Existing Chinese-language utilities may retain their Chinese interface; this guide does not imply that an English interface is available.

## USB setup

1. Identify whether you are connecting the controller's USB serial interface or an ST-LINK probe.
2. Install the corresponding official driver using its installation instructions. For ST-LINK/V2, follow ST's instruction to install the driver before connecting the probe.
3. Connect a data-capable USB cable and check Windows Device Manager for a COM port or recognized debug probe.
4. If no port appears, check the cable, USB port and device identification before reinstalling drivers. USB-C versus Micro-USB depends on the board revision.

## PC monitoring

1. Power and connect the matching controller as described in its quick-start guide.
2. Open MiniBalance or a serial tool appropriate to the firmware's output format. Select the controller's COM port.
3. Set the documented serial baud rate to **128000**. Match the remaining serial settings to the selected firmware.
4. Open the port and select the telemetry/display mode described in the development manual. A generic text terminal does not decode all binary telemetry formats.
5. Close the monitoring port before using a programming tool. Do not send arbitrary commands or tuning values to a moving mechanism.

Use the port selector, baud-rate selector, open/close-port button and receive display. Refer to the illustrated development manual to locate these controls in a Chinese-language utility.

## Firmware programming

Use the [development manual](../02_Development_Manual/Pendulum_Development_Manual.pdf) for the illustrated FlyMcu workflow and the [firmware selector](../04_Firmware_and_Source_Code/README.md) for project choice.

1. Confirm the board MCU and selected application. Stop the mechanism and keep motor movement controlled during programming.
2. Connect the documented serial interface, choose the COM port and select the matching HEX file in FlyMcu.
3. For the documented controller auto-boot circuit, select the fourth reset/boot sequence: DTR low for reset, RTS high for boot. This setting is specific to that circuit; do not apply it to an unverified adapter.
4. Follow the manual's options: verify after programming, run after programming, use RAM ISP and reload the file before programming enabled; continuous programming and write-option settings disabled.
5. Start programming, check the completion and verification result, then reset/run as instructed. Do not assume a successful transfer establishes firmware/hardware compatibility.
6. Reconnect the monitor only after the programming utility releases the port.

For SWD development, use the matching ST-LINK probe and the pinout for the actual board. Check reference voltage and ground; do not infer an LSIP870 connector pinout from the F103C8 guide.

Maintained by LucSys Robotics.
