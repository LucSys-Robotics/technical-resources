# Firmware and source code

We provide 17 independent STM32F103C8 development projects. Choose the mechanism, gear ratio and angle sensor first. No double-stage or STM32F103RCT6 application is included.

| Project group | Mechanism | Selection notes |
|---|---|---|
| Linear / Single_Stage / Hall_30_1 | Single-stage linear | 30:1 Hall motor scaling: 1560 counts; resistive angle sensing |
| Linear / Single_Stage / Hall_20_1 | Single-stage linear | Legacy 20:1 Hall motor scaling: 1040 counts; resistive angle sensing |
| Linear / Single_Stage / GMR | Single-stage linear | PWM GMR pendulum-angle capture; 1040 motor-count scaling; distinct from LSIP870's GMR motor encoder |
| Rotary / Single_Stage | Single-stage rotary | Register, peripheral-library, HAL and LQR alternatives; do not use on a linear mechanism |
| Downward_Stabilization | Linear or rotary, as named | Separate downward-equilibrium teaching examples; not upright balancing firmware |

## Projects and recorded toolchains

| Project | Open | Toolchain recorded in project | Device pack |
|---|---|---|---|
| Linear/Single_Stage/Hall_30_1 / Register | [WHEELTEC.uvproj](Linear/Single_Stage/Hall_30_1/Register/USER/WHEELTEC.uvproj) | 5060960::V5.06 update 7 (build 960)::.\ARMCC | See project / installed target support |
| Linear/Single_Stage/Hall_30_1 / Standard_Peripheral_Library | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_30_1/Standard_Peripheral_Library/USER/WHEELTEC.uvprojx) | 5060960::V5.06 update 7 (build 960)::.\ARMCC | Keil.STM32F1xx_DFP.2.4.1 |
| Linear/Single_Stage/Hall_30_1 / HAL | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_30_1/HAL/MDK-ARM/WHEELTEC.uvprojx) | 5060960::V5.06 update 7 (build 960)::.\ARMCC | Keil.STM32F1xx_DFP.2.4.1 |
| Linear/Single_Stage/Hall_30_1 / LQR | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_30_1/LQR/USER/WHEELTEC.uvprojx) | 5060960::V5.06 update 7 (build 960)::.\ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Rotary/Single_Stage / Register | [WHEELTEC.uvproj](Rotary/Single_Stage/Register/USER/WHEELTEC.uvproj) | 5060061::V5.06 update 1 (build 61)::ARMCC | See project / installed target support |
| Rotary/Single_Stage / Standard_Peripheral_Library | [WHEELTEC.uvprojx](Rotary/Single_Stage/Standard_Peripheral_Library/USER/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Rotary/Single_Stage / HAL | [WHEELTEC.uvprojx](Rotary/Single_Stage/HAL/MDK-ARM/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Rotary/Single_Stage / LQR | [WHEELTEC.uvproj](Rotary/Single_Stage/LQR/USER/WHEELTEC.uvproj) | 5060061::V5.06 update 1 (build 61)::ARMCC | See project / installed target support |
| Linear/Single_Stage/GMR / Standard_Peripheral_Library | [WHEELTEC.uvprojx](Linear/Single_Stage/GMR/Standard_Peripheral_Library/USER/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Linear/Single_Stage/GMR / CubeIDE_HAL | [.cproject](Linear/Single_Stage/GMR/CubeIDE_HAL/.cproject) | STM32CubeIDE 1.10.0; project GCC 7-2018-q2-update | See project / installed target support |
| Linear/Single_Stage/GMR / LQR | [WHEELTEC.uvprojx](Linear/Single_Stage/GMR/LQR/USER/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Downward_Stabilization/Linear / Register | [WHEELTEC.uvproj](Downward_Stabilization/Linear/Register/USER/WHEELTEC.uvproj) | 5060061::V5.06 update 1 (build 61)::ARMCC | See project / installed target support |
| Downward_Stabilization/Rotary / Register | [WHEELTEC.uvproj](Downward_Stabilization/Rotary/Register/USER/WHEELTEC.uvproj) | 5060061::V5.06 update 1 (build 61)::ARMCC | See project / installed target support |
| Linear/Single_Stage/Hall_20_1 / Register | [WHEELTEC.uvproj](Linear/Single_Stage/Hall_20_1/Register/USER/WHEELTEC.uvproj) | 5060061::V5.06 update 1 (build 61)::ARMCC | See project / installed target support |
| Linear/Single_Stage/Hall_20_1 / Standard_Peripheral_Library | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_20_1/Standard_Peripheral_Library/USER/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Linear/Single_Stage/Hall_20_1 / HAL | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_20_1/HAL/MDK-ARM/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |
| Linear/Single_Stage/Hall_20_1 / LQR | [WHEELTEC.uvprojx](Linear/Single_Stage/Hall_20_1/LQR/USER/WHEELTEC.uvprojx) | 5060061::V5.06 update 1 (build 61)::ARMCC | Keil.STM32F1xx_DFP.1.0.5 |

## Build and program

1. Extract the complete selected project to a short local path. Keep internal names, startup files, libraries, include directories and linker configuration together.
2. For Keil projects, install MDK with the recorded ARM Compiler 5 and STM32F1 device support, then open the `.uvproj` or `.uvprojx`. Do not silently switch to ARM Compiler 6.
3. For the GMR CubeIDE HAL project, use STM32CubeIDE 1.10.0 as the project guide baseline. Import an existing project, retain its internal name and inspect the Debug/Release configurations. Its recorded GCC toolchain is 7-2018-q2-update. Resolve any IDE/toolchain mismatch before building; do not regenerate the `.ioc` as a first step.
4. Select the existing target and rebuild. Review all warnings and errors before generating a new HEX.
5. Use the matching [programming method](../06_Software_and_Drivers/README.md). Check the controller, motor, angle sensor and encoder scale before powering the mechanism.

Each project README lists its available HEX files in their existing project locations. Multiple images in one project can represent different builds; the filenames alone do not establish equivalence or which is installed on a unit.

## Validation scope

Project XML, referenced project files and local include directories were checked. C/C++ effective code, preprocessor directives and string literals remain unchanged. The embedded libraries, startup code and existing firmware remain with their projects. Repeated libraries are retained where independent projects require their own relative paths.

Compiler-provided standard headers and the optional disabled operating-system include are not separate package dependencies. Windows-style path casing is preserved for the recorded Windows toolchains.

HEX record lengths and checksums were checked. No Keil/CubeIDE build, on-device programming, controller timing measurement or physical balancing test was performed for this release. Existing HEX files are not represented as rebuilds of the accompanying source.

Maintained by LucSys Robotics.
