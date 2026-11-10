"""CLI for exact pure-Python planner, estimator/controller and synthetic plant."""
import argparse
import json


def main():
    p = argparse.ArgumentParser(description="Independent Python-only swarm tests (no ROS)")
    p.add_argument("--mode", choices=("nominal", "headon", "planner", "estimator"), default="headon")
    p.add_argument("--drones", type=int, default=4)
    p.add_argument("--task", choices=("circle", "line"), default="circle")
    p.add_argument("--schedule", choices=("parallel", "sequential"), default="parallel")
    p.add_argument("--seconds", type=float, default=12.)
    p.add_argument("--seed", type=int, default=22)
    p.add_argument("--relative-speed", type=float, default=.30)
    p.add_argument("--trace-file", type=str, default=None)
    a=p.parse_args()
    if not 4 <= a.drones <= 10:
        p.error("--drones must be between 4 and 10")
    if a.seconds <= 0:
        p.error("--seconds must be positive")
    if a.mode == "nominal":
        from swarm_simulation.offline_bench import simulate
        result=simulate(n=a.drones,task=a.task,seconds=a.seconds,seed=a.seed,acquisition_schedule=a.schedule)
    elif a.mode == "headon":
        from swarm_simulation.recovery_stress import run
        result=run(drones=a.drones,task=a.task,seconds=a.seconds,
                   relative_speed=a.relative_speed,schedule=a.schedule,trace_file=a.trace_file)
    elif a.mode == "planner":
        from swarm_planner.simulate import run
        result=run(n=a.drones,task=a.task,duration=a.seconds,seed=a.seed)
    else:
        from swarm_state_layer.simulate import run
        result=run()
    print(json.dumps(result,indent=2,default=str))


if __name__ == "__main__":
    main()
