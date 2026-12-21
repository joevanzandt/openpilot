# Santa Fe Hybrid · Speed Limit Assist

**Experimental branch for disconnected bench testing.** This revision extends the lookahead build at `68caa3f8fcb0` on the same branch. It has no vehicle validation. Leave the device disconnected from the vehicle.

## When a new limit arrives

The following rules apply to an already active session. The current cruise setting and the proposed target after its offset determine the size of the change. Traffic may hold the actual vehicle speed below the setting.

- With no offset or a fixed offset, an increase or decrease of up to 10 mph is eligible for automatic acceptance. The threshold is the same physical speed in metric mode.
- With a percentage offset, multiply 10 mph by the same factor as the target. At +10% the threshold is 11 mph. At −10% it is 9 mph. The comparison accounts for the 0.1 km/h precision of the stored cruise setting.
- Any larger change requires confirmation. After an automatic or confirmed change, a second change less than five seconds later normally requires confirmation in either direction. The sole exception is a downward correction back to the exact setting before an automatic increase, while that increase is still in effect and the driver has not intervened. At five seconds the ordinary rule resumes for new changes. A pending prompt cannot approve itself when the window ends.
- A press begun before a prompt remains a manual adjustment. Confirmation requires the planner to observe the buttons released after the prompt starts, then a matching press and release for that target. A tap too fast to observe can be missed. A changed target invalidates a pending press. The planner sees the prompt state and has no feedback from the physical display.

The original initial engagement and manual override rules still apply. A speed limit can be wrong or arrive late. The five-second check cannot judge whether a requested maneuver is appropriate for the road.

## Automatic increases and one-change undo

- An eligible automatic increase from the map needs two consecutive matching current readings with distinct, increasing timestamps less than two seconds apart. Repeated planner samples of one publication count once. A missing fix, invalid reading, different candidate or change of source breaks the pair. The resolver holds the previous limit during that check. Decreases and prompts for larger or rapid changes do not wait for a second reading.
- For example, one 45 mph reading between 35 mph readings leaves cruise at 35. Two matching 45 mph readings can raise it to 45. A prompt correction to 35 restores 35. A subsequent 40 or 55 instead of that exact correction requires a fresh press inside five seconds.
- After an automatic change, begin and complete a fresh opposite-direction hold before five seconds have elapsed. Hold **DOWN** after an increase or **UP** after a decrease for the normal long-press interval (50 control ticks, about half a second). This restores the prior cruise setting once. Continued holding and release add no further steps. Undoing a decrease can increase cruise above the newly reported limit.
- The same target stays dismissed through a temporary map outage. A distinct limit is evaluated against the restored setting with the usual size, timing, preview and confirmation rules. A manual adjustment or disengagement still has its usual effect. No undo is armed on engagement, a driver confirmation, a prior held press or at cruise standstill. Taps, same-direction holds and holds outside the window keep their usual functions.
- An automatic adjustment requests a single high chime. The sound request ends before the five-second banner so a quick correction can request another chime. Quiet Mode and higher-priority alerts still take precedence. Sound output and physical button timing require separate hardware checks.

## Anticipating a lower mapped limit

The old calculation subtracted a GPS calendar timestamp from the system's elapsed time. That could make a nearby speed change appear impossibly far away. The Santa Fe resolver uses the monotonic timestamps in the message headers. It checks GPS and map freshness separately and estimates travel since the map reading using speed times the age of that reading.

- The map publisher runs once per second. Both messages must be valid, have timestamps less than two seconds old, and arrive in order. GPS must have a fix. Invalid readings cannot initiate a new map change. The existing source policy can fall back to the vehicle, and loss of all sources leaves the previous setpoint in place.
- A preview requires a known current limit, a lower limit ahead, a positive distance and a vehicle speed above the upcoming posted limit. Higher limits wait for the current zone to change. The inherited distance calculation still uses 1 m/s² and the posted limit before offsets. At 55 mph, a 45 mph limit becomes eligible about 328 ft in advance. This describes the target decision only.
- Slowing down can shrink that calculated distance. While the same two zones remain visible within the original reported range, the lower preview stays selected. If it disappears before the lower zone becomes current, returning to a higher target requires confirmation even after five seconds. A preview also cannot automatically raise an already lower setpoint.
- The five seconds run from the last accepted target change. With a short intermediate zone, the second change can still require confirmation. Timing depends on the approach speed and when map messages arrive.
- A plausible but incorrect map entry can still produce a wrong target. Message timestamps cannot verify the underlying speed signs, the road match or the age of a value republished by the map service. A prediction can arrive late, and a prompt can expire before the sign.

## Inherited behavior

The switch is fixed per drive. It requires the Hyundai 2022–23 Santa Fe Hybrid fingerprint, openpilot longitudinal control, and a cruise setpoint owned by openpilot. There is no change to whether Alpha Long is selected. Stock adaptive cruise, other cars and Zoompilot's separate model-based Set Speed Assist keep their existing paths.

- The planner uses a Santa Fe subclass of SpeedLimitAssist. The card-side arbiter remains passive. The cruise helper separates manual from confirmation presses at button-down.
- The resolver retains sunnypilot's source selection and unfiltered vehicle reading. The map correction also applies to the limit shown in Info and Warning modes when the map is selected.
- The 3X menu restores Car Only, Map Only, Car First, Map First and Combined. A stored Auto value of 2 now means Car First. Prior choices already erased by Zoompilot cannot be recovered. The last saved vehicle configuration is used to preserve options 3 and 4 across restarts.
- The 3X keeps the upstream warning text and sound selection. The web-based sunnylink settings and comma four menu remain Zoompilot's. They may label value 2 as Auto and omit options 3 and 4.
- Model selection, Jetlink, curve controls, steering, following, vehicle interfaces, actuator limits and firmware remain on the pinned Zoompilot build. The host planner still selects among targets and keeps its numerical checks. Matching cruise decisions does not guarantee identical vehicle motion.

## Examples from the offline checks

| Situation | Expected cruise decision |
| --- | --- |
| 35 mph to 45 mph or the reverse, no offset | Automatic when eligible |
| 45 mph to 55 mph after 3 seconds at the previous new limit | Ask for a fresh press |
| 55 mph to 70 mph | Ask for a fresh press |
| 35 mph to 45 mph with +10% | Eligible for 38.5 mph to 49.5 mph before setpoint rounding |
| 55 mph with a 45 mph zone 350 ft away in a fresh map reading | Remain at 55 mph |
| Same map reading 0.5 seconds later at 55 mph | About 310 ft remain. The lower limit is eligible |
| 45 mph with a 55 mph zone ahead | Wait for 55 mph to become current |
| Manual tap from 35 mph to 36 mph, then 45 mph a quarter-second later | Keep the manual setting and prompt |

## Validation boundary

The host checks use synthetic messages, simulated timing and an empty Hyundai fingerprint. They cover control decisions and button timing. They do not validate real map accuracy, the on-device display, driving model behavior, actuation, hardware or vehicle dynamics.

This software is licensed under a custom license requiring permission for use.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
