# Santa Fe Hybrid · Speed Limit Assist

**Experimental branch for disconnected bench testing.** This revision extends the lookahead build at `9a1860ecea4d` on the same branch. It has no vehicle validation. Leave the device disconnected from the vehicle.

## When a new limit arrives

The following rules apply to an already active session. The current cruise setting and the proposed target after its offset determine the size of the change. Traffic may hold the actual vehicle speed below the setting.

- With no offset or a fixed offset, an increase or decrease of up to 10 mph is eligible for automatic acceptance. The threshold is the same physical speed in metric mode.
- With a percentage offset, multiply 10 mph by the same factor as the target. At +10% the threshold is 11 mph. At −10% it is 9 mph. The comparison accounts for the 0.1 km/h precision of the stored cruise setting.
- Any larger change requires confirmation. After an automatic or confirmed change, a second change less than five seconds later normally requires confirmation in either direction. The sole exception is a downward correction back to the exact setting before an automatic increase, while that increase is still in effect and the driver has not intervened. At five seconds the ordinary rule resumes for new changes. A pending prompt cannot approve itself when the window ends.
- A press begun before a prompt remains a manual adjustment. Confirmation requires the planner to observe the buttons released after the prompt starts, then a matching press and release for that target. A tap too fast to observe can be missed. A changed target invalidates a pending press. The planner sees the prompt state and has no feedback from the physical display.

A speed limit can be wrong or arrive late. The five-second check cannot judge whether a requested maneuver is appropriate for the road.

## Ignoring a prompt and changing cruise manually

- Initial engagement still follows the original checks. If a prompt expires without a manual adjustment, cruise stays at the existing setting. Only that posted limit is skipped, even if the map drops out and returns or the offset changes. The next distinct limit is evaluated against the retained setting, including the usual step, timing, preview and map checks. There is no delayed acceptance of the ignored proposal.
- Moving cruise away from the assisted target suspends automatic changes. You can confirm a new proposal or use the cruise buttons to return to the current assisted setting. Release the button on the displayed set speed, including the offset. For example, a 55 mph limit at +13% gives 62.15 mph, displayed as 62 mph. Returning to 62 restores the normal assisted setpoint at the device’s internal precision. The next eligible change can proceed automatically. The step, timing and map checks still apply.
- A matching sign alone, holding a button through the target, an unverified release, a map outage or an approaching lower zone cannot reengage automation this way. An expired prompt leaves the manual override in place. Disengaging ends the session.
- At +13%, a 45 mph zone gives a 50.85 mph target. Ignore a proposed 65 mph zone and cruise stays at 50.85 mph before rounding. A later 55 mph zone gives 62.15 mph, a change of 11.30 mph. It can qualify automatically after two map readings. If you manually chose 52 mph, the same 55 mph zone requires confirmation.

## Automatic increases and one-change undo

- An eligible automatic increase from the map needs two consecutive matching current readings with distinct, increasing timestamps less than two seconds apart. The posted limit and the offset target can each differ by at most 0.00001 m/s (about 0.000022 mph) between readings. This accommodates tiny differences in the map message without rounding the threshold to whole mph. The cruise baseline must stay the same. Repeated planner samples of one publication count once. A missing fix, invalid reading, different candidate or change of source breaks the pair. The resolver holds the previous limit during that check. Decreases and prompts for larger or rapid changes do not wait for a second reading.
- For example, one 45 mph reading between 35 mph readings leaves cruise at 35. Two matching 45 mph readings can raise it to 45. A prompt correction to 35 restores 35. A subsequent 40 or 55 instead of that exact correction requires a fresh press inside five seconds.
- After an automatic change, begin and complete a fresh opposite-direction hold before five seconds have elapsed. Hold **DOWN** after an increase or **UP** after a decrease for the normal long-press interval (50 control ticks, about half a second). This restores the prior cruise setting once. Continued holding and release add no further steps. Undoing a decrease can increase cruise above the newly reported limit.
- The same target stays dismissed through a temporary map outage. A distinct limit is evaluated against the restored setting with the usual size, timing, preview and confirmation rules. A manual adjustment or disengagement still has its usual effect. No undo is armed on engagement, a driver confirmation, a prior held press or at cruise standstill. Taps, same-direction holds and holds outside the window keep their usual functions.

## Speed limit sounds

- A low tone can announce an eligible automatic change when two fresh map messages agree on the approaching limit and the distance is decreasing. The cue is requested once, about 0.65 to 2 seconds before the estimated decision point. For a decrease that point can come before the sign. For a rise it is the sign itself, followed by the existing check for two current map readings.
- The advance cue alone never opens a prompt or changes cruise. A confirmation prompt still uses its normal low tone and direction arrow. A sudden change without a reliable preview can go straight to the high tone. A revised forecast or driver input can cancel an anticipated change.
- Activation and automatic changes request the high tone. The sound system can pick up the request for an extra 0.2 seconds while the alert remains selected. The banner lasts longer. Quiet Mode and higher-priority alerts still take precedence. The sound can be missed. Never rely on hearing either tone to determine the current speed or limit.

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
| Manual tap back to 35 mph in the same 35 mph zone, then a 45 mph zone | Reengage on release and accept the next increase if eligible |

## Validation boundary

The host checks use synthetic messages, simulated timing and an empty Hyundai fingerprint. They cover control decisions and button timing. They do not validate real map accuracy, the on-device display, driving model behavior, actuation, hardware or vehicle dynamics.

This software is licensed under a custom license requiring permission for use.

This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
