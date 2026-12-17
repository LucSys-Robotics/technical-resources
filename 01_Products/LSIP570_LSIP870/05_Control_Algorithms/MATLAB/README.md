# MATLAB and Simulink — single-stage linear pendulum

These files support offline analysis and simulation. They do not provide a verified real-time connection to the physical controller.

| Model set | Start here | Model files |
|---|---|---|
| Resistive angle sensor | [LQR.m](Resistive_Angle_Sensor/LQR.m) | [System model](Resistive_Angle_Sensor/Simulink/system_model_simulation.slx), [multibody pendulum](Resistive_Angle_Sensor/Simscape/simple_inverted_pendulum.slx), [swing-up](Resistive_Angle_Sensor/Simscape/swing_up.slx) |
| GMR angle sensor | [parameter.m](GMR_Angle_Sensor/parameter.m) | [Single pendulum](GMR_Angle_Sensor/single_inverted_pendulum.slx), [R2016b export](GMR_Angle_Sensor/single_inverted_pendulum.slx.r2016b) |

## Open and run

1. Copy the complete selected model set to a working directory. Keep the Simscape `CAD` and `Image` folders alongside their models.
2. Use MATLAB with Control System Toolbox for `lqr` analysis, Simulink for the block models, and Simscape Multibody for the multibody models. Resolve any additional block-specific requirements reported by your MATLAB installation.
3. Set the MATLAB current folder to the selected model set, inspect its parameter script and run that script before opening the associated model. For Simscape, use its model directory so the relative geometry paths resolve.
4. Inspect model initialization, stop time and solver settings before simulation. Do not overwrite a model when testing a different MATLAB release.

The GMR SLX records R2021b; the resistive-angle and Simscape SLX files record R2024b. The `.slx.r2016b` file is retained as a separate export; use a working copy with a `.slx` extension if opening it in MATLAB. Compatibility with another release has not been tested.

## Parameters and interpretation

Keep the two parameter sets separate. They differ in physical parameters and system matrices as well as LQR weighting; substituting only Q does not reproduce the other model. Preserve the defined state-space matrices, Q/R/K, the 0.020 s sampling parameter and the 0.1745 rad initial-angle parameter where defined.

The SLX files and geometry retain their data. Some embedded model annotations may display Chinese; the English guide supplies the navigation context. MATLAB/Simulink execution has not been performed for this release. Neither simulation plots nor theoretical controllers establish that every firmware branch implements the same behavior.

Maintained by LucSys Robotics.
