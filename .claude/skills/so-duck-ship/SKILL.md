---
name: so-duck-ship
description: Take a finished SO-Duck change from the working tree to a complete pull request, and land it on main once the merge is authorized. Use before any commit, push, pull request or merge in this repository.
---

# From a finished change to main

Everything runs from the repository root, on this computer. Nothing here waits on hosted CI, and no step is left for the owner but the word to merge.

## To a pull request

1. `python scripts/state.py`. Look at what has landed and what is open. Start from the newest `origin/main`, or from the pull request that yours builds on. If the state names a Git identity to set, set it.
2. Run the checks that the change can break. `python scripts/run_checks.py` runs the quick workflows' own commands and ends in a table. A line there that says "with Python 3.13, not 3.11" or "with this Python's own packages" is no full pass: `python scripts/run_checks.py --pythons` makes the right environments, once on a computer that has those Python versions. For a change under `hollow/`, `cad/`, `coverage/`, `crosswise/`, `stow/` or `stock/` add `--all`, which needs the CAD packages. For one workflow, name it. For each workflow left out the table names the changed files it may read: #109 was called untouched by the CAD tests, and one of them reads the top README. Run it, or say in the pull request that it did not run and what it may read.
3. Get the change read by someone who did not write it. For a stage command, a watch or anything that says PASS, that is the [stage breaker](../../agents/so-duck-stage-breaker.md). For claims in documents, the [evidence reviewer](../../agents/so-duck-evidence.md). Fix what they find and go on. A review never parks the work.
4. A finished roadmap item leaves [ROADMAP.md](../../../ROADMAP.md)'s tables in the same change. A step for a person goes into [OWNER_TASKS.md](../../../OWNER_TASKS.md) and nowhere else.
5. `python scripts/study_inventory.py`, then `python scripts/verify_study.py`. Add files by name, and commit.
6. Read the diff once for what no pattern knows: anything from the private walking repository. Then `python scripts/push_branch.py`.
7. Open the pull request with `gh api repos/OWNER/REPO/pulls -f title=... -f head=... -f base=main -f body=...`, and `-F draft=true` if a review is still to come. Now that it has a number, add its row to [PULL_REQUESTS.md](../../../docs/PULL_REQUESTS.md) on the same branch. The body says what was before, what is now, what is not proven, and holds the table of step 2.
8. `python scripts/check_merge.py origin/BRANCH`, with several branches in landing order. `READY` is what makes a pull request ready.

**While a pull request is under review, it is a draft.** That is how a session on another computer sees that someone is still at it. In a cloud session `gh api -X POST repos/OWNER/REPO/pulls/NUMBER/ccr/convert_to_draft` sets it and `.../ccr/ready_for_review` takes it off. Elsewhere `gh pr ready NUMBER --undo` and `gh pr ready NUMBER` do. If neither works, a comment that a review is under way, and one when it is over, says it to people. Answer each review comment, also one that you decline.

## To main

Only on the owner's own word for these pull requests. A question is not one, and neither are "save", "finish" or "pr". Then:

```bash
python scripts/land.py NUMBER [NUMBER ...] --word "what the owner wrote"      # --full runs the quick workflows on the merge too
# a short answer such as "Yes" needs the question that names the pull requests: --asked "..."
```

Pull requests that build on each other go into one command, in their landing order, with the drafts taken off: `land.py` sets each onto `main` itself, just before it pushes. The order of those that are open is in [HANDOFF.md](../../../HANDOFF.md).

It makes the merge commit here with the no-reply identity, tests that commit, looks through all that would land for private details, the title of the pull request included, and pushes it only if neither `main` nor the branch has moved. Never use `gh pr merge` or the button: they write a personal address into the public history. If it stops, do what it says and start it again.

Afterwards run `python scripts/state.py`, and tell the owner what is on `main` and what their next step is.
