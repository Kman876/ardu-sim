# ardu-sim

Driving-AI evaluation for an ArduPilot Rover running in the CARLA simulator.

- Software-in-the-loop (SITL) bridge between ArduPilot and CARLA
- Several sensor rigs compared on the same scenarios
- A learned braking policy trained against those rigs
- Scenario tests (clear road, single obstacle, chicane) with repeatable seeds

Status: research prototype. Phase 2 results are in the repo's progress notes.
The weights and traces under `learn/` and `eval/results/` are research
artefacts from simulation runs, not production models.
