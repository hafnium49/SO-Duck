# For assistants working on this repository

Read [HANDOFF.md](HANDOFF.md) first. It has where the work stands, the open pull requests, who each open item waits on, the owner's rules and the lessons so far. The short version:

- **The SO-Duck does not exist yet.** Every figure about it is from simulation, CAD or reading code; say which.
- **This repository is public.** No credentials, addresses, host names, order numbers, seller contacts, personal data, or anything private from the owner's walking repository.
- **One finished item, one pull request.**
  - Run `gh pr list` first; other sessions work here.
  - Base the PR on the one it builds on, and add files by name.
  - Never merge: merging is the owner's.
- **Never add** the CSV files under `collision/`, `legs/`, `search/` and `study/` that show as changed only by their line endings.
- **Before each commit:** `python scripts/study_inventory.py`, then `python scripts/verify_study.py`.
- **Nothing goes onto the robot except by the owner's hand.** Robot commands are written as one ssh command each, never for an interactive login. The robot is never opened or wired while powered.
- **The owner decides:**
  - the build list's decisions 1 to 9;
  - publishing a fork of upstream's runtime, or contacting upstream;
  - where heavy computing runs.
- **Make a new check fail once on purpose** before trusting it. **Check a document's instructions against the code** that carries them out.
- **Before calling a list complete,** go through it item by item and name what is not done.

Checks: `python -m pytest hollow/tests -q`; on the robot line, `python -m pytest robot/tests -q`; `python spikes/ik_guard/make_assets.py && python spikes/ik_guard/check_guard.py --check`. CI runs these and more on each pull request (`.github/workflows/`). On Windows, MuJoCo cannot load a model under a path with non-ASCII characters; use WSL or CI for those tests.
