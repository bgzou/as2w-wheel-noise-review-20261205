# Claims requiring independent review

Treat 01_upstream/colleague_report_v2.md as an upstream hypothesis report, not ground truth. Preserve its internal contradictions.
1. Initial staircase explanation versus v2 command-only energy 2%, versus later summaries still claiming staircase root cause.
2. Does monitor tick cadence identify the motor PD/current-loop rate or a DDS transport upper bound? Those internal rates have not been directly measured.
3. Is adding policy 20ms ZOH delay to the inner wheel velocity feedback loop topologically justified? Audit the loop before using Td=13.5ms to derive critical kd=1.16 or PM=13deg.
4. Is J=0.010 independently identified, or circularly inferred from selected spectral peaks/time constants? A one-pole response need not create a resonant PSD peak.
5. 500Hz native data have Nyquist about250Hz. Audit reported 160-400Hz or 1kHz interpolated spectra for interpolation, aliasing and normalization artifacts.
6. Audit the 4.27Nm band-RMS numbers against figure-caption 0.11Nm and our per-wheel native-rate metrics. Energy versus amplitude units and window definitions must be consistent.
7. Decomposing tau=kd*(target-speed) is a closed-loop algebraic identity, not an independent identification of exogenous mechanical noise. Can command-only model residuals establish that the remaining 98% is mechanically caused?
8. At q derivatives, unwrap angles, detrend/window endpoints, avoid spectral leakage, and account for separate q/dq filter delays before making physical impossibility claims.
9. Quiet stationary operation does not rule out load/speed-dependent servo instability. Weak step-locked response does not prove undocumented driver smoothing.
10. No audio, internal current, precise driver timing, original colleague a1-a31 scripts or figures were supplied locally. Mark those UNKNOWN. Request missing assets instead of claiming reproduction.
11. The historical cldog case used another robot and FLATSTEP v9 weight; current lowjit15b is a different policy. Do not pool causes or evidence.
