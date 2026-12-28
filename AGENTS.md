# For assistants working on this repository

Read [HANDOFF.md](HANDOFF.md) first. It has where the work stands, the owner's rules and the lessons so far. Then run `python scripts/state.py`: it says what has landed since, and what is open. What is open, in what order and on whom it waits is in [ROADMAP.md](ROADMAP.md). The short version:

- **One roadmap.** Open work, its order and its gates go into [ROADMAP.md](ROADMAP.md) and nowhere else, and a finished item is taken off there in the same pull request. `python scripts/check_handoff.py` fails otherwise.
- **The SO-Duck does not exist yet.** Every figure about it is from simulation, CAD or reading code; say which.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts, personal data, or anything private from the owner's walking repository.
- **One finished item, one pull request,** complete, with nothing in it left for the owner. The [ship skill](.claude/skills/so-duck-ship/SKILL.md) has every command. In short:
  - Other sessions work here, some on the owner's own PC, and may be on the same branch ([HANDOFF.md](HANDOFF.md)). Base the PR on the one it builds on, and add files by name.
  - Run the workflows' commands here with `python scripts/run_checks.py`, and put its table into the PR. Nothing waits on hosted CI.
  - Push with `python scripts/push_branch.py`, never with a bare `git push`: it looks for private details first.
  - Before saying a PR is ready, run `python scripts/check_merge.py origin/<branch>`, with several in landing order. A PR under review is a draft.
  - Never merge without explicit authorization for those PRs. A readiness question calls for a recommendation. With the authorization, `python scripts/land.py` makes and tests the merge. GitHub's own merge writes a personal address into the history.
- **A pass that cannot fail is worth nothing.** Give each new check, criterion or gate its fault and see it stop. The robot suite fails on a stage criterion that no test has seen fail. For a change to `robot/`, let the [stage breaker](.claude/agents/so-duck-stage-breaker.md) try it.
- **The CSV files** under `collision/`, `legs/`, `search/` and `study/` are kept byte for byte, so a change shown there is real. On an older branch they still show as changed by their line endings alone: never add them for that.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`.
- **Nothing goes onto the robot except by the owner's hand,** and the builder never gets access to it. Robot commands are written as one ssh command each, never for an interactive login. The robot is never opened or wired while powered.
- **No silent human tasks, and as few as possible.** A person's task goes only into [OWNER_TASKS.md](OWNER_TASKS.md), after trying to design it away, and is told to the owner. `python scripts/check_owner_tasks.py` fails on any other line that gives the owner a task without linking the list.
- **The owner decides,** and meanwhile the work goes on with the defaults in [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one):
  - the build list's decisions 1 to 9;
  - publishing a fork of upstream's runtime, or contacting upstream;
  - where heavy computing runs.
- **Check a document's instructions against the code** that carries them out.
- **Before calling a list complete,** go through it item by item and name what is not done.

For a question about progress, run `python scripts/check_handoff.py`. Report offline coverage separately from measured [stage results](docs/STAGE_REVIEW.md). State the tested revision, failed limits and what remains open. What is current is in the handoff ([skill](.claude/skills/so-duck-handoff/SKILL.md)). A progress report is written when the owner asks for one, as `docs/Progress_Report_<date>.md`; [the first](docs/Progress_Report_2026-12-23.md) stands as it was written.

The [review workflow](.claude/skills/so-duck-review/SKILL.md) maps claims to checks. `python scripts/run_checks.py --list --all` prints every check there is. For the guard alone use `python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check`. See [setup and running times](HANDOFF.md#setting-up-on-another-pc). On Windows use WSL for MuJoCo tests if the model path contains non-ASCII characters.
