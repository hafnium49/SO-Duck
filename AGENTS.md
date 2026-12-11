# For assistants working on this repository

Read [HANDOFF.md](HANDOFF.md) first. It has where the work stands, the pull requests and what each covers, who each open item waits on (for the owner, [OWNER_TASKS.md](OWNER_TASKS.md)), the owner's rules and the lessons so far. The short version:

- **The SO-Duck does not exist yet.** Every figure about it is from simulation, CAD or reading code; say which.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts, personal data, or anything private from the owner's walking repository.
- **One finished item, one pull request.**
  - Run `git fetch` and `gh pr list` first; other sessions work here, and may be on the same branch. Before quoting another repository, fetch it too.
  - Base the PR on the one it builds on, and add files by name.
  - Push with `python scripts/push_branch.py`: the privacy check and the push in one command.
  - Before saying a PR is ready, run `python scripts/check_merge.py origin/<branch>`: a green branch can still fail on `main`.
  - Never merge without the owner's word.
- **Never add** the CSV files under `collision/`, `legs/`, `search/` and `study/` that show as changed only by their line endings.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`.
- **Nothing goes onto the robot except by the owner's hand.** Robot commands are written as one ssh command each, never for an interactive login. The robot is never opened or wired while powered.
- **No silent human tasks, and as few as possible.** A person's task goes only into [OWNER_TASKS.md](OWNER_TASKS.md), after trying to design it away, and is told to the owner. `python scripts/check_owner_tasks.py` fails on any other line that gives the owner a task without linking the list.
- **The owner decides,** and meanwhile the work goes on with the defaults in [OWNER_TASKS.md](OWNER_TASKS.md#decisions-that-wait-on-no-one):
  - the build list's decisions 1 to 9;
  - publishing a fork of upstream's runtime, or contacting upstream;
  - where heavy computing runs.
- **Make a new check fail once on purpose** before trusting it. **Check a document's instructions against the code** that carries them out.
- **Before calling a list complete,** go through it item by item and name what is not done.

Checks: `python scripts/check_owner_tasks.py`; `python scripts/test_git_tools.py`; `python -m pytest hollow/tests -q`; `python -m pytest robot/tests -q`; `python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check`. CI runs these and more on each pull request (`.github/workflows/`); [HANDOFF.md](HANDOFF.md#setting-up-on-another-pc) gives each workflow's running time. `hollow` is the long one, about half an hour. On Windows, MuJoCo cannot load a model under a path with non-ASCII characters; use WSL or CI for those tests.
