#!/usr/bin/env bash
# 서행 양보 판단기 Space 스윕(보완 폴더 기본값, 시간 측정용 래퍼)
cd <작업폴더>/density
PY=<경로>/다운로드/team-final/autonomous-driving-sim/.venv-carla/bin/python
for fr in "$@"; do
  timeout 900 $PY -B late.py ${SWEEP_TAG:-S}_$fr $fr WRAP=plain_python.sh > /dev/null
  f=$(tail -1 late_runs.jsonl | python3 -c "import json,sys; print(json.load(sys.stdin)['folder'])")
  python3 sumrun.py $f | head -2 | tr '\n' ' ' | cut -c1-420 >> ${SWEEP_LOG:-sweep.log}; echo >> ${SWEEP_LOG:-sweep.log}
done
echo DONE >> ${SWEEP_LOG:-sweep.log}
