#!/bin/bash
set +u
/lio_ws/run_zup2.sh pointlio calib
sleep 3
/lio_ws/run_zup2.sh iglio calib
echo ZUP_CALIB_DONE
