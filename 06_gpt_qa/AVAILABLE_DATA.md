# Available data

Primary: all ten 20261203 session directories (four motion and six dry-run), ten laptop console logs, source ZIP manifests and inventory. Complete numeric logs are retained after metadata redaction, with ordered split parts.
The colleague report discusses three motion runs; a fourth kd2 motion run (165949) is included as a replication opportunity.
Independent native-cadence session metrics and fixed-position text excerpts are included. The baseline source bundle has source/config and model hashes; kd05/kd10 runtime source snapshots have not been independently recovered, so source text is baseline-only unless session hashes prove equality.
Historical: 081212 cldog full logs and earlier independent report, separate from lowjit15b.
Missing: colleague analysis_1203_wheel_noise/a1-a31, all referenced figures, audio, internal motor telemetry, independent body velocity/load truth, contemporaneous calibration/firmware details.
Not redistributed: ONNX weights, compiled executables, unrelated source archives and third-party SDK. License/public distribution status of those binaries is not established; identities retained by SHA. Original raw ZIPs contain redundant logs and identifying metadata; public canonical text plus ZIP inventories are supplied instead.

Full large logs are now losslessly gzip-compressed per part for reliable publication. Browser reviewers must use text excerpts or ask for exact ranges; reassemble.py reconstructs and checks all numeric rows.
