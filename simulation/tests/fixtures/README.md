# Scripted scenarios (planned)

Fixtures will provide repeated unique observations with monotonic simulation timestamps, confidence, marker identity, lateral errors, yaw errors, range and simulated vehicle status. Add tests for:
- acquisition gating and frame deduplication;
- missing/wrong marker or expired observations;
- XY convergence followed by yaw-induced XY drift;
- yaw wrapping near +/-180 degrees;
- command acknowledgments and delayed/no responses;
- LOSS before LAND and different LAND-stage target loss policies;
- verifying disarm + landed status rather than inferring touchdown from range alone.
