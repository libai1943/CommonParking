# HOPE

Author-released SAC policy, action masking, transformer observations and near-goal RS policy fusion.

[Official publication](https://doi.org/10.1109/TITS.2025.3550417). Archive identity: A0109.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

The published SAC0 checkpoint is unchanged. Arrival uses the common 1cm/1degree pose criterion instead of the author simulator footprint-overlap criterion.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

The author SAC checkpoint is executed through `RunPolicy.py`, then imported with `ImportFiveSecondHope`. Obtain the upstream source at commit `2accab93e8602bd7dac780078a012574cc2cb4d7`. Model loading precedes online timing.

From the CommonParking root, run `python planners/HOPE/RunPolicy.py --source path/to/HOPE/src --cases cases --output my-policy-trials --trials 30`. In MATLAB, call `ImportFiveSecondHope('my-policy-trials','my-results')`, then run the common evaluation on `my-results`. The expected official checkpoint identity is in `checkpoint.json`; Python dependencies are listed in `requirements.txt`.
