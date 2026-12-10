"""The SO-Duck's walking script, for the scripts folder of upstream's Open_Duck_Mini_Runtime at c1876c5.

SO-Duck's robot/tools/make_fork.py adds this one file to a checkout of upstream's runtime; no file
of upstream's is changed. It runs upstream's own walking script, v2_rl_walk_mujoco.py in this
folder, through SO-Duck's soduck.walk, which must be installed (SO-Duck's robot/INSTALL.md).
Run it from this folder, as upstream's script is run:

    python3 soduck_walk.py --onnx_model_path <policy file>
"""

import sys
from pathlib import Path

from soduck.walk import main, upstream_rlwalk

RLWalk = upstream_rlwalk(Path(__file__).resolve().parent)

if __name__ == "__main__":
    sys.exit(main(RLWalk))
