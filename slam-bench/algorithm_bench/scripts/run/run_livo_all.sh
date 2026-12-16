#!/bin/bash
set +u
/src/run_livo.sh static livo 420
sleep 3
/src/run_livo.sh calib livo 420
echo LIVO_ALL_DONE
