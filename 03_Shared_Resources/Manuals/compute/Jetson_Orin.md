# Jetson Orin deployment boundaries

Evidence: supplier Orin manual V5.0 dated 2026-03-13, WT carrier documentation, and the JP6.2-named Humble source snapshot dated 20260903. This is a documented workflow, not a tested recovery procedure or a universal Jetson image.

## Select the platform

Identify the exact Jetson module and carrier revision. The supplied manual separates JP5.1.5 / ROS1 from JP6.2 / ROS2. A module/storage replacement or JetPack migration uses a platform setup route distinct from restoring a matched existing version. Do not apply an old carrier DTB patch merely because both systems are called Orin.

WT Orin Super carrier documentation distinguishes V1.0, V1.1 and V1.1.1 GPIO/connector changes. Its stated 9–19 V input / nominal 12 V is **carrier-specific**, not a claim for every Orin board. Do not connect a 24 V chassis battery directly based on the battery specification. The JP6 AN002 v1.1 carrier note was tested with JP6.1; that is not proof of JP6.2 compatibility.

## Deployment sequence

1. Obtain the module/carrier-supported JetPack package and board-specific instructions through [NVIDIA's downloads](https://developer.nvidia.com/embedded/downloads) and the carrier manufacturer. Select the exact release; do not choose a newer release solely by date.
2. Back up application data, sensor calibration and network settings privately. Select the correct recovery interface and target storage using the exact board manual.
3. Use the official supported installation process for a new module or version migration. Supplier-specific flash bundles are not included here; no substitute command or download is implied.
4. Boot and verify storage, power, USB and network before installing ROS. Use the matching ROS distribution and architecture.
5. Build the selected [public chassis packages](../../ROS2_Drivers/chassis-drivers/humble-20260903/README.md), then add only licensed, matched sensor/application dependencies.

## Recovery and diagnosis

No compatible robot disk image was provided for this preparation. If a restore file is later supplied, first verify its checksum, complete extraction, target module/carrier/storage, release and licensing. Review accounts, SSH keys, wireless profiles and application credentials in isolation before redistribution. A successful flash is not evidence of valid USB, GPIO or sensor behavior.

If USB devices fail after a version change, compare the carrier revision and device-tree package before altering ROS. If a shared library fails to load, check CPU architecture and JetPack/accelerator ABI rather than copying another workspace's `.so`. Record the exact boot/build error with credentials removed. Runtime and hardware acceptance remain to be performed on the matched platform.
