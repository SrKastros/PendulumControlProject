"""Command line: ``pendulum-lab train``, ``evaluate``, ``export`` and ``serve``."""

import argparse
import json
from pathlib import Path

from .robot import MODES, repository
from .train import SIMULATORS


def main(arguments: list[str] | None = None) -> None:
    """Runs one command. ``pendulum-lab --help`` lists them."""
    parser = argparse.ArgumentParser(prog="pendulum-lab", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    def add(name: str, text: str) -> argparse.ArgumentParser:
        command = commands.add_parser(
            name,
            help=text,
            description=text,
            formatter_class=argparse.ArgumentDefaultsHelpFormatter,
        )
        command.add_argument("--sim", choices=SIMULATORS, default="mujoco", help="simulator")
        command.add_argument("--device", default="cpu", help="cpu or cuda:0")
        return command

    train = add("train", "Train a policy with PPO.")
    train.add_argument("--robots", type=int, default=2048, help="robots simulated at once")
    train.add_argument("--iterations", type=int, default=600, help="updates of the network")
    train.add_argument("--mode", choices=MODES, default="torque", help="mode of the commands")
    train.add_argument("--seed", type=int, default=1, help="seed of all random numbers")
    train.add_argument("--output", type=Path, help="folder of the run")
    train.add_argument("--resume", type=Path, help="checkpoint to go on from")
    train.add_argument(
        "--install", action="store_true", help="also make it the policy of the rl controller"
    )

    installed = repository() / "config/policy_rl.json"
    evaluate = add("evaluate", "Check a policy on many robots with goals it has not seen.")
    evaluate.add_argument("--policy", type=Path, default=installed, help="policy file")
    evaluate.add_argument("--robots", type=int, default=256, help="robots simulated at once")
    evaluate.add_argument("--seconds", type=float, default=10.0, help="simulated time")
    evaluate.add_argument("--nominal", action="store_true", help="no difference to the model")

    export = commands.add_parser("export", help="Turn a checkpoint of RSL-RL into a policy file.")
    export.add_argument("checkpoint", type=Path, help="model_N.pt")
    export.add_argument("--mode", choices=MODES, default="torque", help="mode it was trained with")
    export.add_argument("--output", type=Path, default=installed, help="policy file")

    serve = add("serve", "Be the robot of 'pendulum_rig --backend link'.")
    serve.add_argument("--port", type=int, default=47360, help="UDP port on this computer")
    serve.add_argument("--view", action="store_true", help="show the robot")
    serve.add_argument("--library", type=Path, help="libpendulum_c.so, if not in build/")

    a = parser.parse_args(arguments)
    if a.command == "train":
        from .train import train as run

        path = run(a.sim, a.robots, a.iterations, a.mode, a.seed, a.device, a.output, a.resume)
        print("Policy:", path)
        if a.install:
            installed.write_text(path.read_text())
            print("Installed as", installed)
    elif a.command == "evaluate":
        from .policy import Policy
        from .train import evaluate as run

        policy = Policy.load(a.policy)
        result = run(policy, a.sim, a.robots, a.seconds, a.nominal, a.device)
        print(json.dumps(result, indent=2))
    elif a.command == "export":
        import torch

        from .policy import Policy

        state = torch.load(a.checkpoint, map_location="cpu", weights_only=True)
        policy = Policy.from_state(state["actor_state_dict"], a.mode)
        policy.save(a.output, f"Exported from {a.checkpoint.name}, iteration {state['iter']}.")
        print("Policy:", a.output)
    else:
        from .serve import serve as run

        run(a.sim, a.port, a.view, a.device, a.library)


if __name__ == "__main__":
    main()
