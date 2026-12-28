---
name: so-duck-handoff
description: Learn from recent SO-Duck work and save it, by bringing HANDOFF.md, the rules, skills, agents, tools and checks up to date. Use when asked for a handoff, for lessons learned, or after several pull requests have landed.
---

# Lessons and handoff

The result is one pull request, taken there by the [ship skill](../so-duck-ship/SKILL.md). It is not a progress report: one of those is written only when the owner asks for it, into `docs/`, and tells of its own period.

1. **Find what happened.** `python scripts/state.py --check` names what has landed and is not in the handoff. Read those pull requests with their reviews and later commits. Commits pushed to a branch after it landed count too.
2. **Look for what went wrong or cost time,** not for what was done. For each: what was the fault, what let it through, and what would have shown it earlier? A fix that came after a merge is the best place to start.
3. **Turn a lesson into the strongest thing it can be,** in this order:
   1. a program that cannot make the mistake;
   2. a test or script that fails on it: give it the real fault, from the old commit if there is one, and see it fail;
   3. a hook, for a slip in the shell;
   4. a question in an agent or a step in a skill;
   5. a sentence in the lessons of [HANDOFF.md](../../../HANDOFF.md#lessons-from-the-work-so-far).
4. **Correct what is there instead of adding beside it.** A rule that a tool now keeps shrinks to the tool's name. Guidance that nobody follows is wrong or in the wrong place: find out which.
5. **Write the state so that it ages well.** The snapshot names its commit in the form ``Snapshot of `main` at `abc1234` ``, which `state.py` reads. What a command can tell is not written down. Rows for pull requests go into [PULL_REQUESTS.md](../../../docs/PULL_REQUESTS.md), open work into [ROADMAP.md](../../../ROADMAP.md), a person's steps into [OWNER_TASKS.md](../../../OWNER_TASKS.md).
6. **Say what still can go wrong,** with the figures and where they come from, and what has never been tried.
7. **Look again just before the end.** Other sessions go on meanwhile. Run `state.py` once more, and bring in what has landed.

Nothing private goes in: this repository is public, and a lesson about private work is told without it or left out.
