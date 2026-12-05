# Metrics method and limits

CONFIRMED: statistics recomputed locally from the four motion sessions, without dropping the additional kd2 run at 16:59.
Select WALK intervals by policy source tick; select corresponding monitor and command rows. Raw monitor has 14 prefix fields and 6 fields per physical DDS motor; FL/FR/RL/RR = slots 13/12/15/14.
Measure 80-200Hz torque RMS in contiguous 1s Hann windows at the actual monitor cadence (about 500Hz); use one-sided Parseval normalization, no interpolation to claim extra bandwidth. Report per-wheel median/p95 over windows. Neither filtering nor a spectral band identifies acoustic energy or a physical cause.
The calls are separate runs with different trajectories, temperatures, elapsed times and load; matching source-level gains does not make them a fully randomized single-variable causal experiment.
Excerpts are fixed-time-position samples for browsing, not the complete record. Full sanitized records are under 03_field_logs, split by lines into ordered <=4MB text parts.

Full large logs are now losslessly gzip-compressed per part for reliable publication. Browser reviewers must use text excerpts or ask for exact ranges; reassemble.py reconstructs and checks all numeric rows.
