#!/usr/bin/env bash
# G stage 4: reliability of tuned Newton hydroelastic settings in the Study 2 Newton scenes (study2_dynamic: location
# incl. tilted-cylinder rim, roll, transient step; study2_opposing: squeeze, hinge). Base setting (SDF 64, band 6 mm,
# reduction on, 4 substeps) = the existing E5 rows. Here: cheap (SDF 32, band 2 mm, 1 substep) and no reduction.
cd "$(dirname "$0")/.."
D=../report/SiT/data; export SIT_CONTACT_MODEL=train SIT_COLLISION=mujoco
for CFG in "cheap 32 0.002 1 1" "noreduce 64 0.006 0 4"; do set -- $CFG
  export SIT_HYDRO_RES=$2 SIT_HYDRO_BAND=$3 SIT_HYDRO_REDUCE=$4 SIT_SUBSTEPS=$5
  for P in C F bump_s6; do
    nice uv run python newton19/study2_dynamic.py $D/study2_expG_rel_$1.json location,roll,transient $P 2>&1 | grep -E "^(location|roll|transient)\|.*hydro" | cut -c1-200
    nice uv run python newton19/study2_opposing.py $D/study2_expG_rel_opp_$1.json $P 2>&1 | grep -E "^squeeze.*hydro" | cut -c1-200
  done; done
