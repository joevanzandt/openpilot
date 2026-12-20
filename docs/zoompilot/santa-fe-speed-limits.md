# Santa Fe Hybrid · Speed Limit Assist

**Offline review only. A cruise button release from before a new speed-limit prompt can accept the new speed.** In a synthetic run, a driver released + at 1.15 s after stepping from 35 to 36 mph. A 45 mph limit arrived at 1.40 s. Both this branch and the pinned sunnypilot controller set cruise to 45 mph without a second press. Unmodified Zoompilot stayed at 36 and prompted. This behavior is part of the upstream match and is a reason to withhold the branch from road use.

## What changes

The branch starts at [Zoompilot 2026.12.08](https://github.com/zoompilot/zoompilot/commit/61b238dab3b9cb216ad574b89d71c095c7bc8e97) and follows [sunnypilot dev 2026.003.000](https://github.com/sunnypilot/sunnypilot/commit/66772d4b6a722ca2edc7dd0558a11baabc9daed2) from December 18, 2026. The upstream assist controller in the two snapshots is byte-identical. It reads button releases for half a second. Zoompilot normally uses a separate cruise arbiter on this vehicle.

The switch is fixed per drive. It requires the Hyundai 2022–23 Santa Fe Hybrid fingerprint, openpilot longitudinal control, and a cruise setpoint owned by openpilot. There is no change to whether Alpha Long is selected. Stock adaptive cruise, other cars and Zoompilot's separate model-based Set Speed Assist keep their existing paths.

- The planner runs the original SpeedLimitAssist. The card-side arbiter stays passive, so there is one owner. The original confirmation and setpoint hooks consume planner state.
- The resolver uses sunnypilot's map lookahead, source selection and unfiltered vehicle reading. Source selection also determines the limit shown in Info and Warning modes.
- The 3X menu restores Car Only, Map Only, Car First, Map First and Combined. A stored Auto value of 2 now means Car First. Prior choices already erased by Zoompilot cannot be recovered. The last saved vehicle configuration is used to preserve options 3 and 4 across restarts.
- The 3X warning text and chimes use the upstream event mappings. The web-based sunnylink settings and comma four menu remain Zoompilot's. They may label value 2 as Auto and omit options 3 and 4.
- Model selection, Jetlink, curve controls, steering, following, vehicle interfaces, actuator limits and firmware remain on the pinned Zoompilot build. The host planner still selects among targets and keeps its numerical checks. Matching cruise decisions does not guarantee identical vehicle motion.

## Examples from the offline checks

All speeds below are cruise settings in mph. The examples use Map Only, zero offset, an engaged system and an active session before the limit changes.

| Input | Zoompilot | This branch and sunnypilot dev |
| --- | --- | --- |
| 55 to 65 | 55 | 65 |
| 65 to 45, confirmed with − | 65 with the planner capped at 45 | 45 |
| 35 to 36 by hand, then 45 a quarter-second after release | 36 with a prompt | 45 without another press |

These cases concern set speeds, not measured road speeds. A driver-selected change above the confirmation threshold may be followed by automatic target changes. Temporary sign loss can retain the last valid limit. The upstream map code also carries a known timing caveat about upcoming limits. Test recorded routes and process timing independently before drawing conclusions about a particular car.

## Validation boundary

The companion archive includes repeatable synthetic comparisons with the upstream reference and the test record. The Python host uses the real message schemas and the Hyundai parameter builder with an empty synthetic fingerprint. It replaces device parameters, messaging transport, hardware and other host services. Curve targets are held out of the comparison. There is no live car, actuator output, actual route replay, hardware-in-the-loop check, on-device display test or signed release. The test results cover the sampled inputs only.

This software is licensed under a custom license requiring permission for use.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
