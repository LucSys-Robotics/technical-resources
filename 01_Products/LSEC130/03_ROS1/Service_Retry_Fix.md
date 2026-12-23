# LSEC130 ROS 1 Service Retry and p-Key Fix

Revision: 2026-12-23. Maintained by LucSys Robotics.

## Corrected Behavior

Previously, a failed `set_charge_mode` attempt incremented `call_time` but compared `max_callcount > 10`. The default value could loop indefinitely; a value above ten could stop after the first failed call. The loop now compares the number of failed attempts against the supplied limit and checks ROS shutdown before starting another attempt. The default permits at most ten total service calls, including the initial call. Success (`response.name == "true"`) stops the loop immediately. The existing 0.1-second spacing is preserved between failed attempts.

The lowercase `p` branch previously called `set_charge_mode()` without its required argument and raised `TypeError`. It now calls `set_charge_mode(self.chargeflag)`, matching the existing mode-publishing path. It re-sends the current mode rather than selecting or toggling a new one. It is not a stop command; an active mode may cause chassis motion. Low-voltage and periodic work still executes in the same iteration.

## Compatibility

- Package, executable, node and launch names are unchanged.
- `/set_charge` remains `turtlesim/Spawn`; the mode is sent in request field `x`, and only the literal response name `"true"` is success.
- `set_charge_mode(value, max_callcount=10)` and its `None` return behavior are unchanged. The integer limit counts all attempts; nonpositive limits make no service calls.
- Mode values, topics, message types, TF frames, parameters, pose-file format, navigation/low-battery rules and CAN/UART protocols are unchanged.
- The 2-second service-discovery wait and the existing failure message are retained. No new dependency is required.

## Executable Verification

From the repository root:

```bash
python3 -m unittest discover -s tests -p test_ros1_auto_recharge.py -v
python3 -m unittest discover -s tests -v
```

The 12 new regression tests execute the production controller class with mocked ROS/service/time/terminal dependencies. They cover first/final-attempt success, false replies, service exceptions, mixed outcomes, limits 1/3/11, nonpositive limits, discovery timeout, shutdown before/between calls, lowercase `p` with modes 0/1/2, and unchanged flag-publishing payloads. They fail against the previous implementation and pass after the fix. All 23 repository tests pass.

## Validation Limits

No ROS runtime, catkin build, firmware programming or robot/battery operation was performed. An attempt bound is not an RPC timeout: an individual synchronous service call can still block. Retry exhaustion returns without a success/failure result, and callers retain their previous behavior; there is no new state rollback or guaranteed physical stop. These cases require matched chassis integration and hardware testing before unattended operation.

Existing English PDFs have no affected retry/p-key description and remain unchanged. The current behavior is documented in this note, the [ROS 1 guide](README.md), [product README](../README.md) and [validation record](../Validation.md).
