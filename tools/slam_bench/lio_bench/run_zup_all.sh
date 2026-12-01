#!/bin/bash
set +u
/lio_ws/run_zup.sh pointlio
sleep 3
/lio_ws/run_zup.sh iglio
echo ZUP_ALL_DONE
