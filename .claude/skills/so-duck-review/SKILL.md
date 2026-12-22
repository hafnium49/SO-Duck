---
name: so-duck-review
description: Review SO-Duck roadmap status, engineering evidence or a PR against its tested revision. Select offline checks and report physical gates separately. Use for SO-Duck handoffs and readiness reviews.
---

# SO-Duck evidence review

Start in the repository root. Read [HANDOFF.md](../../../HANDOFF.md) and [AGENTS.md](../../../AGENTS.md). Refresh with `git fetch origin` and `gh pr list`. Record the revision, PR base and head, local changes and which files actually changed. Use an isolated checkout for generated assets. Never run a hardware command or load a private record in this review.

## Pick the evidence that can answer the question

| Claim | Offline check | Limit on the conclusion |
| --- | --- | --- |
| Roadmap progress | `python scripts/check_handoff.py` and [stage review](../../../docs/STAGE_REVIEW.md) | A documented review can end in a failed design limit. List those limits. |
| Original Duck record | `bash spikes/ready-to-build/test_sitting.sh` | Stand-in only. Check missing fields, a failed transfer, observation freshness, first temperatures on retry and unconfirmed shutdown separately. |
| Converted wiring and behavior | `python -m pytest robot/tests -q` | Check skips against [the CI setup](../../../.github/workflows/robot.yml). Confirm the 17 destinations independently of the driver's own ID map. |
| Printed links or mount | `python -m pytest -q hollow/tests/test_print_variation.py hollow/tests/test_link_profiles.py hollow/tests/test_stiffness.py` | These are regressions. For changed inputs follow the [study commands](../../../hollow/LINK_PROFILES.md#reproduction). Check units, full precision, both skin models, both contacts and screw demand. |
| Stored or rounded support | `python spikes/handoff/check_paths.py` | Seven layouts, both stances, both replays and jaw ranges. The 5 mm unloaded threshold gives no walking qualification. |
| Publication | `python scripts/test_git_tools.py` and `python scripts/check_owner_tasks.py` | Check the proposed branches together with `scripts/check_merge.py` in landing order. Regenerate the inventory on the actual resolved tree if needed. |

For an engineering change, follow the [work order](../../../docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md). Trace each changed input to affected exports, calculations and claims. Name the Physical Engineering revision when used. Distinguish a saved report, a replay and a fresh solver run. A successful process can still report a failed factor or excess load.

## Close the review

- Try a failing example before trusting a new check. Repeat after a fix. Verify the final commit against the diff, the current base and actual check runs. An earlier automated summary may describe another commit.
- If hosted CI cannot run because of billing, reproduce the affected workflow locally and list runs, skips and gaps. Keep the hosted status accurate.
- Report each finding with location, reproducer, expected result, observed result and consequence. Separate readiness to merge from readiness to fabricate or walk. Keep physical and policy prerequisites in [the build plan](../../../BUILD_PLAN.md) and existing [owner sequence](../../../OWNER_TASKS.md). Review alone grants no merge authority.
