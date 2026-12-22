# Alpha large Kronos v1.2 on comma 3X

This optional experimental model runs in the 3X's onboard QCOM slot. It requires no external accelerator.
The normal v27 catalog, default pick and big model catalog remain in place.

## Selecting it

With the vehicle off, open **Models → Small Model → Full frame experiment**. Refresh the list on Wi-Fi if the catalog is empty.
Record the name of the current small model before switching. Selecting **Alpha large Kronos v1.2** and confirming
**Download & Check** requests two files. A successful check changes the small model selection for the next drive.
An active Jetlink big model can still take precedence over the small model.

The manager verifies the SHA-256 of both files and starts a separate offroad check. It runs the 3X QCOM loader, both
camera transforms, recurrent inference, lead and plan decoding, action conversion and message construction with synthetic
inputs. The timing check measures 40 warmed-up inferences with images already in memory. Mean inference must be below
50 ms for a 20 Hz model. This omits camera capture and live system load. No control messages are sent.

If a file fails verification, check connectivity and retry. If **3X check failed** appears, keep the previous model
selected. The worker output identifies the failing stage. With both files cached, the following command runs the same
check offroad without changing the selected model.

```sh
python3 -m openpilot.sunnypilot.modeld_v2.kronos_check
```

This check cannot establish safe road behavior, traffic light recognition, stopping distance or sustained timing.
An experimental model should be evaluated with offline replays before relying on its outputs.

## Switching back

While offroad, select the previous small model and wait for verification to finish before switching to an older branch.
The pre-change code has no foveated camera loader. The recovery branch preserves source code only.
Device settings, learning, cached files and maps are separate from Git.

## Sources

- [Experimental sunnypilot runtime](https://github.com/sunnypilot/sunnypilot/tree/81b724e249ad5ac3dbd7929778471a6722acfa80/openpilot/sunnypilot/modeld_v2)
- [QCOM build 952](https://github.com/sunnypilot/sunnypilot/actions/runs/50659454443)
- [Published ALKV1.2 entry](https://github.com/sunnypilot/sunnypilot-models/blob/cf4d3a3afe65528d8a3a2ebdb60cc72c58da9b2f/docs/driving_models_v26.json)
