# For assistants working on this repository

Read [HANDOFF.md](HANDOFF.md) first. It has where the work stands, the pull requests and what each covers, the owner's rules and the lessons so far. What is open, in what order and on whom it waits is in [ROADMAP.md](ROADMAP.md). The short version:

- **One roadmap.** Open work, its order and its gates go into [ROADMAP.md](ROADMAP.md) and nowhere else, and a finished item is taken off there in the same pull request. `python scripts/check_handoff.py` fails otherwise.
- **The SO-Duck does not exist yet.** Every figure about it is from simulation, CAD or reading code; say which.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts, personal data, or anything private from the owner's walking repository.
- **One finished item, one pull request.**
  - Run `git fetch` and `gh pr list` first; other sessions work here, and may be on the same branch. Before quoting another repository, fetch it too.
  - Base the PR on the one it builds on, and add files by name.
  - Push with `python scripts/push_branch.py`: the privacy check and the push in one command.
  - Before saying a PR is ready, run `python scripts/check_merge.py origin/<branch>`: a green branch can still fail on `main`.
  - Match review and checks to the current commit. Rehearse stacked PRs together in landing order. Regenerate a conflicting inventory from the resolved files, then verify it. A scratch merge changes no PR.
  - Never merge without explicit authorization for those PRs. A readiness question calls for a recommendation. Keep both author and committer on a GitHub no-reply identity.
- **The CSV files** under `collision/`, `legs/`, `search/` and `study/` are kept byte for byte, so a change shown there is real. On an older branch they still show as changed by their line endings alone: never add them for that.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`.
- **Nothing goes onto the robot except by the owner's hand.** Robot commands are written as one ssh command each, never for an interactive login. The robot is never opened or wired while powered.
- **No silent human tasks, and as few as possible.** A person's task goes only into [OWNER_TASKS.md](OWNER_TASKS.md), after trying to design it away, and is told to the owner. `python scripts/check_owner_tasks.py` fails on any other line that gives the owner a task without linking the list.
- **The owner decides,** and meanwhile the work goes on with the defaults in [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one):
  - the build list's decisions 1 to 9;
  - publishing a fork of upstream's runtime, or contacting upstream;
  - where heavy computing runs.
- **Make a new check fail once on purpose** before trusting it. **Check a document's instructions against the code** that carries them out.
- **Before calling a list complete,** go through it item by item and name what is not done.

For progress reports, run `python scripts/check_handoff.py`. Report offline coverage separately from measured [stage results](docs/STAGE_REVIEW.md). State the tested revision, failed limits and what remains open. The [review workflow](.claude/skills/so-duck-review/SKILL.md) maps claims to checks. For the baseline use `bash spikes/ready-to-build/test_sitting.sh` with stand-ins only. If billing prevents hosted CI, run the relevant workflow steps locally and document any gaps.

Run `python scripts/check_owner_tasks.py`, `python scripts/test_handoff.py`, `python scripts/test_git_tools.py`, `python -m pytest hollow/tests -q` and `python -m pytest robot/tests -q`. For the guard use `python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check`. See [setup and CI timings](HANDOFF.md#setting-up-on-another-pc). On Windows use WSL or CI for MuJoCo tests if the model path contains non-ASCII characters.
