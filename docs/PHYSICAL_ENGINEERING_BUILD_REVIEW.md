# Evaluate Codex Physical Engineering across the SO-Duck build

**Recommendation:** try the plugin as an optional, read-only design reviewer for the whole conversion from an Open Duck Mini V2 and SO-101 arm to SO-Duck. Use copies of exports and existing reports first. Adopt it only where it finds issues or makes evidence easier to reproduce than the current workflow. This is a proposal, not an executed review or hardware result.

Follow the gates in [BUILD_PLAN.md](BUILD_PLAN.md), with [DESIGN.md](DESIGN.md) and [HANDOFF.md](HANDOFF.md) as context. The [plugin documentation](https://github.com/openai/community-plugins/blob/main/plugins/physical-engineering/README.md) describes STEP inspection, electronics-to-enclosure checks, simulation handoffs and build documentation. It does not establish that the SO-Duck models or Windows runtime are supported without a compatibility check.

| Build area | What the plugin could review | What remains authoritative |
| --- | --- | --- |
| Mechanical assembly | Register exported parts at their assembly datums. Check the converted torso, all three custom parts, stock servo interfaces, tool access and moving clearances. Include the neck mount as one example, not the scope of the review. | Native CadQuery design, existing clearances and load checks, and eventual printed fit. |
| Electronics and packaging | Compare board and connector envelopes with torso space; audit cable access and routing against the wiring and conversion guides. Flag missing dimensions or component models. | [WIRING.md](WIRING.md), [CONVERSION.md](CONVERSION.md), and existing electrical checks. Do not infer electrical safety from fit. |
| Motion and control interfaces | Check that geometry revisions, frames and joint limits agree between exports and the public MuJoCo model. Review existing collision and pose replays for untested transitions. | Repository replays, control tests and existing qualification gates. No claims about the walking policy or real operation. |
| Fabrication, assembly and bring-up | Reconcile printable files, parts and fasteners, assembly order and test artifacts across the build list, [hollow build guide](hollow/BUILD.md) and [bring-up checklist](BRINGUP.md). Flag contradictions, not new owner tasks. | The existing build plan and hardware gates. No fabrication, purchases, wiring or powered operation in this evaluation. |

## Evidence before adoption

1. Pin the repository and plugin revisions; verify the CAD runtime on Windows. Keep native sources unchanged, use public inputs only, and record unavailable inputs separately.
2. Use a known-clear assembly pair and a deliberately interfering scratch copy to check whether the plugin discriminates between fit, intended contact and collision. Cross-check its measurements with the existing CAD checks.
3. Run the review across all four build areas, not just the fit control. For each finding, record the affected gate, revision, source or measurement, confidence and whether it is new or already known. Mark missing geometry, harness assumptions, and untested motion as unknown.
4. Keep the plugin optional unless it provides repeatable, actionable findings or materially reduces review effort. Do not add a CI dependency or change a build gate as part of this proposal.

No plugin run, new geometry, load simulation or hardware validation is claimed.
