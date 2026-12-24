---
name: so-duck-review
description: Review SO-Duck roadmap status, engineering evidence or a PR against its tested revision. Select offline checks and report physical gates separately. Use for SO-Duck handoffs and readiness reviews.
---

# SO-Duck evidence review

Start in the repository root. Read [HANDOFF.md](../../../HANDOFF.md) and [AGENTS.md](../../../AGENTS.md). Run `python scripts/state.py` for what has landed and what is open. Record the revision, PR base and head, local changes and which files actually changed. Use an isolated checkout for generated assets. Never run a hardware command or load a private record in this review.

## Pick the evidence that can answer the question

| Claim | Offline check | Limit on the conclusion |
| --- | --- | --- |
| Roadmap progress | `python scripts/check_handoff.py` and [stage review](../../../docs/STAGE_REVIEW.md) | A documented review can end in a failed design limit. List those limits. |
| Original Duck record | `bash spikes/ready-to-build/test_sitting.sh` | Stand-in only. Check missing fields, a failed transfer, observation freshness, first temperatures on retry and unconfirmed shutdown separately. |
| Converted wiring and behavior | `python -m pytest robot/tests -q` | Check skips against [the CI setup](../../../.github/workflows/robot.yml). Confirm the 17 destinations independently of the driver's own ID map. |
| A stage command, watch or gate stops on a fault | `python -m pytest robot/tests -q`, the whole of it, then the [stage breaker](../../agents/so-duck-stage-breaker.md) | A green suite shows the faults somebody thought of. [Criteria never seen failing](../../../robot/tests/criteria_never_seen_failing.txt) are not evidence. |
| Printed links or mount | `python -m pytest -q hollow/tests/test_print_variation.py hollow/tests/test_link_profiles.py hollow/tests/test_stiffness.py` | These are regressions. For changed inputs follow the [study commands](../../../hollow/LINK_PROFILES.md#reproduction). Check units, full precision, both skin models, both contacts and screw demand. |
| Stored or rounded support | `python spikes/handoff/check_paths.py` | Eleven layouts, both stances, both replays and jaw ranges. The 5 mm unloaded threshold gives no walking qualification. |
| Publication | `python scripts/check_merge.py origin/BRANCH`, several in landing order | It names the commit that the last review read. A review of an older one does not cover what came after. |

For an engineering change, follow the [work order](../../../docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md). Trace each changed input to affected exports, calculations and claims. Name the Physical Engineering revision when used. Distinguish a saved report, a replay and a fresh solver run. A successful process can still report a failed factor or excess load.

## Close the review

- Try a failing example before trusting a new check. Repeat after a fix. Verify the final commit against the diff, the current base and actual check runs. An earlier automated summary may describe another commit.
- Run the affected workflows here with `python scripts/run_checks.py NAME` and give its table, skips and gaps included. Nothing waits on hosted CI.
- Report each finding with location, reproducer, expected result, observed result and consequence. Separate readiness to merge from readiness to fabricate or walk. Keep physical and policy prerequisites in [the roadmap](../../../ROADMAP.md) and existing [owner sequence](../../../OWNER_TASKS.md). Review alone grants no merge authority: the [ship skill](../so-duck-ship/SKILL.md) has the way to `main`.
- Say what was read and what was tried. A review that finds nothing covers only that.
