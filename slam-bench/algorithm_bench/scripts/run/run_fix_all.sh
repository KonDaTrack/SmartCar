#!/bin/bash
set +u
/lio_ws/run_fix.sh pointlio
sleep 3
/lio_ws/run_fix.sh iglio
echo FIX_ALL_DONE
