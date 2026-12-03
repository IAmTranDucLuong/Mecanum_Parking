# Results, provenance and deferred work

## What has actually been observed

The operator reported that the checkpoint at step 18,000 ran successfully on the real MentorPi M1 for normal-bay trials and that the tested left-side cases were OK. The number of independent trials, contacts, final footprint errors and three-second hold measurements were not supplied. Therefore this repository reports **qualitative real-robot observations**, not a numerical success rate, full six-case benchmark, or verified safety claim. `evidence/real_trials_template.csv` is blank on purpose.

The simplified Isaac scene caused the same model to rotate and stop outside the bay. Removing the outer walls did not resolve that observation. At the investigated start pose, ACT produced roughly `[0.090, -0.0014, -0.192]`; on a nearby real training scan it produced roughly `[0.071, -0.0004, 0.0005]`. Nearest real-vs-sim clipped valid range-bin MAE was about 0.46 m. This supports investigating input/environment mismatch; it does not establish a unique cause. The model also made incorrect actions on some real input frames.

## Historical checkpoint: preserve its identity

The tested `outputs/act_cases_158_001/checkpoints/018000/pretrained_model` was trained before the scope was reduced:

- 160 accepted demonstrations were collected across eight groups.
- Two normal-bay bags had empty scan/action streams and were excluded.
- The remaining **158 episodes included 40 rotate-and-reverse narrow-bay demonstrations**.
- Whole-episode split: **110 training, 24 validation, 24 test**.
- ACT trained 20,000 steps, batch 16, chunk 10, one executed action per inference, CUDA, learning rate 1e-5.
- Validation selected **18,000**, with a moving relative error score **0.4389**. Lower is better; always-zero is approximately 1 for the aggregate axes used by this metric. This score is not parking success probability.
- The final step-20,000 training loss was about 0.149, which is not a rollout metric.

The rank values in `evidence/reported_validation_ranking.csv` are transcribed from operator-supplied console output, rounded to four decimals. Full logs/checkpoints/dataset are not available in this Git repository. Test-set rollout/offline results have not been supplied.

Observed step-18,000 moving MAEs:

| Case | vx (m/s) | vy (m/s) | wz (rad/s) |
|---|---:|---:|---:|
| forward_left | 0.02409 | 0.02685 | 0.00078 |
| forward_right | 0.03633 | 0.02742 | 0.00063 |
| lateral_left | 0.00120 | 0.05360 | 0.00078 |
| lateral_right | 0.01122 | 0.03553 | 0.04032 |
| reverse_left | 0.04383 | 0.03817 | 0.00060 |
| reverse_right | 0.03873 | 0.02848 | 0.00059 |

These rows are a subset of validation from the **mixed-case model**, not a new six-case-only model. Errors during stopped intervals and other case errors remain in the original local validation CSVs.

## Current six-case workflow

New collection supports only normal-bay forward/reverse/lateral starts on both sides. It does not offer narrow-bay data collection. Filtering the historical raw collection selects 120 normal-bay accepted entries and should retain 118 usable NPZ episodes after the two known failures. With three validation and three test episodes per case, the derived split is 82/18/18. Run the converter to confirm this; a six-case-only model has **not yet been trained or evaluated** as part of the supplied results.

Do not rename the old checkpoint as a six-case-only model. Filtering an export does not retroactively change a model's training data. Keep the historical artifact if comparing old and new models.

## Known limitations

- Several demonstration commands exceeded the intended 0.10 m/s linear limit: examples include 0.189 and -0.200 m/s. Deployment clamps each axis to 0.10 m/s and can therefore execute a different trajectory. Preserve original labels and record the mismatch rather than pretending the limits were uniform.
- Model input is a full LiDAR scan encoding; furniture and walls are real geometry, not merely sensor noise. The model can depend on lab context. It does not receive a selected maneuver/case ID, target pose, camera, or odometry.
- Receipt-time alignment uses a zero-order hold. It does not synchronize hardware clocks, determine command publishers or prove actual velocity.
- Neighboring trial starts can be correlated across random episode splits. Use held-out sessions/layouts for a stronger generalization claim.
- CPU inference may exceed the target 100 ms control interval. Timing is logged; software guards do not replace hardware stopping.
- The usable bay depth is still to be confirmed independently of the reported 14 cm wall/box thickness. Do not claim full-footprint success for physically impossible geometry.

## Future work for the professor's report

Rotate-and-reverse parking into a narrow bay is an unfinished extension. In initial real trials, the robot rotated but had not completed reversing into the bay. The default 15 s trial cap is one possible factor; longer-trial evidence is still pending. Analyze whether the policy requests reverse after rotation, improve complete transition demonstrations, and investigate history or goal conditioning if perceptually similar states require different actions. This work is excluded from the current collection manual and success claims.

Other planned improvements: measured room/sensor calibration, consistent teleoperation limits, command arbitration with manual takeover, independent-session evaluation, a published dataset/checkpoint manifest and a 2–3 minute real-KIT video.
