#!/bin/sh
# copy host sitl/ (source of truth) to the guest ~/ardu-sim/sitl
tar -C /home/kaif/ardu-sim -cf - --exclude=last_run --exclude=__pycache__ --exclude=checks sitl/bridge.py sitl/run.py sitl/scenarios.py sitl/rover.parm sitl/README.md 2>/dev/null \
  | ~/carla-vm/vmssh 'mkdir -p ~/ardu-sim/sitl && touch ~/ardu-sim/carla.lock && tar -C ~/ardu-sim -xf -'
