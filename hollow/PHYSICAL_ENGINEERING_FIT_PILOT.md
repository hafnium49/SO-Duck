# Neck-mount CAD fit-check pilot

**Status: proposed, not run.** Evaluate the [Codex Physical Engineering verification workflow](https://github.com/openai/community-plugins/blob/main/plugins/physical-engineering/README.md#try-it-on-your-project) as a second check on the SO-Duck neck mount. Matching screw holes is necessary but does not establish clearance in the assembled part. The pilot does not change the model, add a dependency, or operate hardware.

## Inputs and comparison

- Pin the repository commit and plugin revision. Use the [neck-mount STEP](parts/neck_socket_mount.step), the original SO-101 base motor holder cited by the [hollow arm design](README.md), and the same servo envelope for both. Compare at the installed servo datum, in millimetres; do not compare the donors' raw file origins.
- Use the original holder as the reference for seating faces, locating features and screw alignment. Use the **final fused** mount in the Duck assembly to check the servo insertion path, screw and driver access, cable exit, adjacent shell clearance and clearance across the existing joint range. Record intended contacts separately from interference. Treat any missing or approximate envelope as unknown, not a pass.
- Verify the CAD runtime on Windows before adopting it. Start with export copies and keep existing native files and checks as the source of truth. Do not add the plugin to CI or project dependencies during the pilot.

## Evidence for adoption

1. Run a positive control with a deliberately interfering placement in a scratch copy, alongside a known-clear case. The check must identify the expected clash and distinguish it from the clear case before interpreting the production assembly.
2. Record revisions, transforms, poses tested, minimum gap in millimetres, closest feature pair and any modeled assumptions. Use the existing CAD requirements where specified; do not invent a pass threshold where none exists. Identify which checks are static or sampled rather than claiming that a sampled pass proves continuous clearance.
3. Cross-check at least one limiting pair and the stock seating interface with the existing CadQuery workflow. Investigate disagreements. Keep the plugin as an optional review aid only if it reproduces the controls, reports traceable measurements and adds useful evidence over the existing checks.

These are geometry checks only. They do not qualify fall-load strength, account for actual print variation, or validate a physical assembly. The [strength analysis](STRENGTH.md) and printed-part validation remain separate.
