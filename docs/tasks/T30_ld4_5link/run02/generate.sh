#!/bin/bash
# Regenerate docs/tasks/T30_ld4_5link/run02/sweep_3d.{csv,png} from the S4-corrected sports
# rear five-link geometry (configs/parts/susp_kinematics/kin/5link_rear_sports.yaml,
# toe_link chassis z 0.3265 m). Run from the repository root.
#
# Generator: tools/kinematics/fivelink_3d_solver.py (unchanged since run01), default sweep
# wheel travel -0.05..+0.05 m in 11 points, steer_rack_dy 0.
# Environment used for the committed files: Python 3.8, numpy 1.24.4, scipy 1.10.1,
# matplotlib 3.5.3, PyYAML. Two runs gave byte-identical csv and png.
#
# run01 is kept as history. It was made from the pre-correction geometry (toe_link chassis
# z 0.32 m); this command on that geometry reproduces run01/sweep_3d.csv byte for byte.
# Consumer: tests/unit/test_suspension_lookup.cpp FiveLinkNativeKinematics.MatchesLookupAtGridPoints.
set -euo pipefail
python3 tools/kinematics/fivelink_3d_solver.py \
  --config configs/parts/susp_kinematics/kin/5link_rear_sports.yaml \
  --out docs/tasks/T30_ld4_5link/run02
