@AGENTS.md

# Resume SO-Duck

Read [the saved handoff](HANDOFF.md#resume-in-claude-code) first. Its revision is a snapshot. Refresh Git and the PR list before using it. The [roadmap](ROADMAP.md), the only one, and [stage evidence](docs/STAGE_REVIEW.md) distinguish completed offline work from physical progress.

Run `python scripts/check_handoff.py` for the recorded counts. Use [the review skill](.claude/skills/so-duck-review/SKILL.md) for the relevant offline tests. The [evidence reviewer](.claude/agents/so-duck-evidence.md) can compare public sources and test output when an independent review is requested. It cannot run tests or authorize an action.

For a roadmap question, answer from [ROADMAP.md](ROADMAP.md) and give both counts, the tested revision, remaining limits and next gate. Keep owner actions in [the existing list](OWNER_TASKS.md). A request for a PR ends with a tested PR unless the user explicitly authorizes merging it.
