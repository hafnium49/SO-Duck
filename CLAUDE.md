@AGENTS.md

# Resume SO-Duck

A session here starts with the output of `python scripts/state.py`: where `main` is, what has landed since the handoff, and the open pull requests. If it did not show, run it. Then read [the saved handoff](HANDOFF.md#resume-in-claude-code).

| For | Use |
| --- | --- |
| A question about what is open or next | [ROADMAP.md](ROADMAP.md), the only roadmap. Give both counts of `python scripts/check_handoff.py`, the tested revision, the remaining limits and the next gate |
| A claim, a result or a pull request to judge | The [review skill](.claude/skills/so-duck-review/SKILL.md), with the [evidence reviewer](.claude/agents/so-duck-evidence.md), which cannot run anything |
| A change to a stage, a watch or a check | The [stage breaker](.claude/agents/so-duck-stage-breaker.md), which tries to get a false PASS on the simulated bus |
| A commit, a push, a pull request, a merge | The [ship skill](.claude/skills/so-duck-ship/SKILL.md) |
| Lessons, a handoff | The [handoff skill](.claude/skills/so-duck-handoff/SKILL.md) |

A request for a PR ends with a tested PR unless the user explicitly authorizes merging it. Keep owner actions in [the existing list](OWNER_TASKS.md). A [hook](.claude/hooks/guard.py) refuses a bare `git push`, GitHub's own merge, `--no-verify`, and a commit under an address that is not a no-reply one, and says what to run instead.
