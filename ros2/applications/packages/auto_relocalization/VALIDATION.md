# Validation scope

Prepared 2026-12-08. Source package version remains 0.0.0.

The active node was compared with the original using Python ASTs with documentation strings removed: executable structure and runtime constants are unchanged. Python files were syntax-parsed without importing ROS or running application nodes. Configuration values and the complete Apache-2.0 license are retained. The installed configuration path and launch dependency declarations were reviewed as a separate packaging correction.

The reproducible static checks are in [test_source_contract.py](test/test_source_contract.py). They inspect packaging, entry points, imports, launch/configuration references and motion-output absence; they do not simulate a ROS graph or prove numerical correctness.

Six source-contract checks passed. All 26 declared parameter defaults match the original and YAML values. A reviewed `setup.py build` / `install_data` check in an isolated host temporary directory also passed: the active module, ament resource marker, manifest, LICENSE, launch file and configuration were copied to their expected destinations. This checks Python packaging and data installation only; byte compilation was disabled and no ROS node was imported or executed.

`BUILD_VERIFIED`: **NOT_RUN** for ROS/colcon. `RUNTIME_VERIFIED`: **NOT_RUN**. `HARDWARE_VERIFIED`: **NOT_RUN**. The preparation host has no ROS installation/colcon and no running Docker service. Native Python syntax and metadata checks do not substitute for these tests. The original ament lint tests require the target ROS dependencies and were not executed; the upstream copyright test retains its original skip marker.

Future validation on a supported Humble system: resolve dependencies, build/install with colcon, verify the installed YAML and launch, run the existing ament tests, then exercise recorded scan/map/odom cases with known poses, low-confidence/symmetric scenes, absent scans and map errors. Record accuracy, failure behavior and timing for that dataset before any vehicle test. Hardware validation must identify sensor extrinsics, map convention, odometry and the consuming localization/navigation stack.
