# AS2-W wheel-noise independent review 2026-12-05

Purpose: critically review lowjit15b walking noise and kd intervention evidence. This is an evidence publication, not a verified root-cause verdict or deployment release.

## Read first
1. [Available data and gaps](06_gpt_qa/AVAILABLE_DATA.md)
2. [Colleague report v2, preserved claims](01_upstream/colleague_report_v2.md)
3. [Independent recomputation](02_our_analysis/session_metrics.json)
4. [Methods](02_our_analysis/METRICS_METHOD.md)
5. [Claims to audit](02_our_analysis/CLAIMS_TO_REVIEW.md)
6. [Baseline deployment manifest](01_upstream/deployment_manifest.json)
7. [Baseline controller](01_upstream/baseline_source/deploy/robots/as2w/lowjit15b/lowjit15b_controller.hpp)
8. [Source/provenance manifest](MANIFEST.json)

01_upstream = colleague report and baseline source, not verified hypotheses. 02_our_analysis = independent descriptive metrics and historical audits. 03_field_logs = sanitized logs preserving numeric rows. 06_gpt_qa = question/answer protocol.

Current object: as2w-f35s44-lowjit-scurve-20261203, wheel velocity servo, tested kd variants. Historical cldog/FLATSTEP v9 is a separate object and robot.

Public files have private addresses, local account names and device serials redacted. Source SHA and published SHA are deliberately different where redaction/encoding applies. No model weights/ELF/SDK distribution license is granted here. Selected first-party source is included for this authorized review; existing source notices remain in place.
All conclusions must carry CONFIRMED / OBSERVED / INFERRED / UNKNOWN and a file path. Inaccessible files must be declared unread. No acoustic or motor-internal root cause is established by this repository alone.

Full large logs are now losslessly gzip-compressed per part for reliable publication. Browser reviewers must use text excerpts or ask for exact ranges; reassemble.py reconstructs and checks all numeric rows.
