# Hardware and chassis troubleshooting

This guide condenses supplier chassis troubleshooting V1.0 dated 2026-07-01, hardware wiring notes and calibration guidance. Those sources cover several supplier families; use them only after matching the controller, motor/encoder, TYPE and chassis. They do not establish new LucSys model specifications.

Start from the exact [model page](../../01_Products/README.md), [electrical references](../Electrical/controllers/README.md), [hardware overview](Hardware_and_System_Overview.md) and [firmware selection](Firmware_Selection.md). Preserve connector pin numbers and the drawing's revision. A controller drawing is not a complete accessory power or arm wiring specification.

| Symptom | Check first | Next evidence to collect |
|---|---|---|
| No serial device | Cable/bridge identity, power, OS enumeration and account permissions | USB ID, actual device path, controller label; do not install unrelated drivers |
| Port opens but feedback is absent | Baud/protocol match, exclusive port ownership, correct physical port | Non-sensitive driver error and matched firmware version |
| TYPE/self-check fault | Physical board revision, firmware target, encoder/motor connection against the drawing | Displayed fault and TYPE, exact wiring reference; do not bypass self-check |
| Wrong wheel direction or odometry | Kinematics target, encoder type/direction and firmware calibration | Safely observed direction/feedback; do not compensate by arbitrary ROS gains |
| Persistent straight-line drift | Mechanical alignment, wheel/motor differences and correct firmware | Distinguish persistent drift from a startup transient; Ackermann steering alignment first |
| Sensor missing after compute update | USB/network device identity, carrier/DTB, architecture and driver version | Sensor model and exact OS/JetPack change |
| Voltage readout differs from expected | Exact feedback scaling, controller firmware and battery configuration | Recorded reading and independently established reference; not a new threshold |

## Safe diagnostic boundary

Remove the robot from normal operation before inspecting wiring; isolate power according to the delivered instructions. For powered commissioning use an appropriate restrained test arrangement and accessible physical stop. Do not unplug/reassign motor or encoder wiring under power.

Some supplier diagnostic firmware removes self-checks and continuously drives motors at differing PWM. It is **not** a customer default troubleshooting step. Likewise, bypassing self-checks in self-build examples does not establish safe operation. Escalate such tests to a configuration-matched service bench rather than flashing a generic test image.

The drift note's adjustment scheme is version-specific. It does not justify changing PID, encoder scaling or steering values across models. Record the actual calibration before any authorized firmware update; retain all safety logic and thresholds.

## A useful support record

Provide model/configuration, board and firmware labels, motor/encoder and sensor models, OS/ROS versions, exact symptom, steps to reproduce and the relevant drawing revision. Include redacted logs; omit credentials, Wi-Fi profiles and private maps. Separate software feedback, observed physical behavior and untested expectations. This is usually enough to identify the next check without repeated requests for unrelated information.
