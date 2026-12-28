# CLAUDE.md

AToM (ICRA 2025, arXiv 2502.05792): prediction of human motion for a robot planner with a two- or three-player
game solver whose behavioural parameters (speed limit and social radius of every agent) are updated by an
Unscented Kalman Filter after every step. ROS 1 Noetic, C++11 and Python 3.8.

## Architecture (`src/`)
- `helpers`: messages (`Point4D*`, `SolverParams*`) and `trigger.py`, which waits for Enter and sets `/trigger`.
- `ilq_solver`: modified ILQGames library (`src/`, `include/ilqgames`), UKF (`include/kalman`), one node per scenario
  (`exec/simple_2_agent_exchange.cpp`, `corridor_3_agent.cpp`, `2_agent_narrow_door.cpp`), parameters in `config/*.yaml`.
- `simu_1`, `simu_2`, `simu_3`: exchange, corridor overtake, doorway. Each has a scripted human, a robot that takes the
  first planned step, the MPC (`mpc*.py`), a plot node and the baselines (`baseline_*.py`; constant velocity, Social
  Force, Trajectron++, MemoNet).
- One step: `/trigger` true -> `/observed_human` -> prediction (`/predicted_human` or `/game_results`) -> `/robot_plan`
  -> `/current_robot` -> UKF (`/solver_params`). Predictions start from the previous human position.
- Rounds: the prediction node keeps running, the other nodes are restarted with new speed and detour values.

## Build and run
- Upstream: `catkin build` or `catkin_make_isolated` (not `catkin_make`: `ilq_solver` globs `${CMAKE_SOURCE_DIR}/src`),
  replace `PATH_TO_YOUR_WS`, `roslaunch simu_1 2_agent_exchange.launch`, `restart_simu_1.sh -d <detour> -v <speed>`.
- There are no tests and no metric scripts upstream.

## Docker section
- `Dockerfile`: Noetic, CPU only; usage in its header. Default: scenario 1 with AToM, Social Force, constant velocity.
- `docker/run_rounds.py`: replaces `trigger.py` and `restart_simu_*.sh`; runs the paper's rounds and records all messages.
- `docker/evaluate.py`: ADE, detour, minimum distance, steps, collisions; `docker/paper_values.json` holds the values
  read from Figs. 2 and 3 of the paper.
- `docker/fetch_weights.sh`: public weights of Trajectron++ and MemoNet (inference only).
