# Santa Fe Hybrid · Speed Limit Assist

**Experimental branch for disconnected bench testing.** This is a change to the Speed Limit Assist confirmation policy on top of `santa-fe-sla` at `6e942417564f`. It has no vehicle validation. Leave the device disconnected from the vehicle.

## When a new limit arrives

The following rules apply to an already active session. The current cruise setting and the proposed target after its offset determine the size of the change. Traffic may hold the actual vehicle speed below the setting.

- With no offset or a fixed offset, an increase or decrease of up to 10 mph is eligible for automatic acceptance. The threshold is the same physical speed in metric mode.
- With a percentage offset, multiply 10 mph by the same factor as the target. At +10% the threshold is 11 mph. At −10% it is 9 mph. The comparison accounts for the 0.1 km/h precision of the stored cruise setting.
- Any larger change requires confirmation. After an automatic or confirmed change, a second change less than five seconds later requires confirmation in either direction. At five seconds the ordinary rule resumes for new changes. A pending prompt cannot approve itself when the window ends.
- A press begun before a prompt remains a manual adjustment. Confirmation requires the planner to observe the buttons released after the prompt starts, then a matching press and release for that target. A tap too fast to observe can be missed. A changed target invalidates a pending press. The planner sees the prompt state and has no feedback from the physical display.

The original initial engagement and manual override rules still apply. A speed limit can be wrong or arrive late. The five-second check cannot judge whether a requested maneuver is appropriate for the road.

## Inherited behavior

The switch is fixed per drive. It requires the Hyundai 2022–23 Santa Fe Hybrid fingerprint, openpilot longitudinal control, and a cruise setpoint owned by openpilot. There is no change to whether Alpha Long is selected. Stock adaptive cruise, other cars and Zoompilot's separate model-based Set Speed Assist keep their existing paths.

- The planner uses a Santa Fe subclass of SpeedLimitAssist. The card-side arbiter remains passive. The cruise helper separates manual from confirmation presses at button-down.
- The resolver uses sunnypilot's map lookahead, source selection and unfiltered vehicle reading. Source selection also determines the limit shown in Info and Warning modes.
- The 3X menu restores Car Only, Map Only, Car First, Map First and Combined. A stored Auto value of 2 now means Car First. Prior choices already erased by Zoompilot cannot be recovered. The last saved vehicle configuration is used to preserve options 3 and 4 across restarts.
- The 3X warning text and chimes use the upstream event mappings. The web-based sunnylink settings and comma four menu remain Zoompilot's. They may label value 2 as Auto and omit options 3 and 4.
- Model selection, Jetlink, curve controls, steering, following, vehicle interfaces, actuator limits and firmware remain on the pinned Zoompilot build. The host planner still selects among targets and keeps its numerical checks. Matching cruise decisions does not guarantee identical vehicle motion.

## Examples from the offline checks

| Situation | Expected cruise decision |
| --- | --- |
| 35 mph to 45 mph or the reverse, no offset | Automatic when eligible |
| 45 mph to 55 mph after 3 seconds at the previous new limit | Ask for a fresh press |
| 55 mph to 70 mph | Ask for a fresh press |
| 35 mph to 45 mph with +10% | Eligible for 38.5 mph to 49.5 mph before setpoint rounding |
| Manual tap from 35 mph to 36 mph, then 45 mph a quarter-second later | Keep the manual setting and prompt |

## Validation boundary

The host checks use synthetic messages, simulated timing and an empty Hyundai fingerprint. They cover control decisions and button timing. They do not validate real map accuracy, the on-device display, driving model behavior, actuation, hardware or vehicle dynamics.

This software is licensed under a custom license requiring permission for use.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
