"""Check, train, resume, evaluate or play a simulated D1 Max PPO policy."""

import argparse
from datetime import datetime
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / "src/rl_locomotion/config/diagnostic.yaml"
sys.path.insert(0, str(ROOT / "src"))


def arguments() -> argparse.Namespace:
    """Keep task selection separate from checkpoint-based operations."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    check = commands.add_parser("check", help="Check the selected task and motor reset.")
    train = commands.add_parser("train", help="Train PPO from a YAML task definition.")
    resume = commands.add_parser("resume", help="Continue a checkpoint in a new directory.")
    evaluate = commands.add_parser("eval", help="Evaluate deterministic policy actions.")
    play = commands.add_parser("play", help="Watch a policy in a desktop MuJoCo viewer.")
    export = commands.add_parser("export", help="Export a getup actor to ONNX.")
    export.add_argument("checkpoint", type=Path, help="Trusted getup checkpoint.")
    export.add_argument("--output", type=Path, required=True, help="New export directory.")
    train.add_argument("--init-checkpoint", type=Path, help="Initialize getup weights without the optimizer.")
    for cmd in (check, train):
        cmd.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="Task YAML.")
    for cmd in (resume, evaluate, play):
        cmd.add_argument("checkpoint", type=Path, help="Trusted D1 Max PPO .zip or .pt checkpoint.")
    train.add_argument("--output", type=Path, help="New run directory. Default: task and timestamp.")
    for cmd in (resume, evaluate):
        cmd.add_argument("--output", type=Path, required=True, help="New result directory.")
    for cmd in (train, resume, evaluate, play):
        cmd.add_argument("--device", choices=("auto", "cpu", "cuda"), help="PyTorch device.")
    for cmd in (train, resume):
        cmd.add_argument("--steps", type=int, help="Additional transitions, rounded up to a rollout.")
    train.add_argument("--envs", type=int, help="Number of independent environments.")
    for cmd in (evaluate, play):
        cmd.add_argument("--pose", choices=("lying", "standing", "drop", "mixed", "suite"),
                         help="Initial pose for getup. Suite cycles lying, standing and drop.")
        cmd.add_argument("--episodes", type=int, default=1 if cmd is play else 3)
        cmd.add_argument("--seed", type=int, default=10000, help="First evaluation seed.")
    evaluate.add_argument("--video", action="store_true", help="Write playback.mp4 with FFmpeg.")
    return parser.parse_args()


def main() -> None:
    """Choose the rendering backend before importing MuJoCo and run one command."""
    args = arguments()
    if args.command == "play":
        os.environ["MUJOCO_GL"] = "glfw"
    # Limit thread oversubscription for small policies and spawned workers.
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ.setdefault(key, "1")
    from rl_locomotion import RESULTS
    from rl_locomotion.rl.tasks import RUNNERS
    from rl_locomotion.rl.training import load_config

    if args.command in ("check", "train"):
        config = load_config(args.config)
        backend = RUNNERS[config["task"]]
        if args.command == "train" and not args.output:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            args.output = RESULTS / "runs" / config["task"] / args.config.stem / f"{stamp}_s{config['seed']}"
    else:
        backend = {".zip": "sb3", ".pt": "rsl_rl"}.get(args.checkpoint.suffix)
        if not backend:
            raise ValueError("Expected .zip (SB3) or .pt (RSL-RL).")
    options = {}
    if backend == "rsl_rl":
        from rl_locomotion.rl.runners import rsl_rl as runner

        if args.command == "train":
            options["init_checkpoint"] = args.init_checkpoint
        elif args.command in ("eval", "play"):
            options["pose"] = args.pose or "suite"
    else:
        from rl_locomotion.rl.runners import sb3 as runner

        if args.command == "export" or getattr(args, "pose", None) or getattr(args, "init_checkpoint", None):
            raise ValueError("Export, pose selection and weight initialization require a getup task.")
    if args.command == "check":
        runner.check_environment(config)
    elif args.command == "train":
        runner.train(args.output, config_path=args.config, steps=args.steps, envs=args.envs,
                     device=args.device, **options)
    elif args.command == "resume":
        runner.train(args.output, resume=args.checkpoint, steps=args.steps, device=args.device)
    elif args.command == "export":
        runner.export(args.checkpoint, args.output)
    else:
        runner.evaluate(
            args.checkpoint, episodes=args.episodes, seed=args.seed, device=args.device or "cpu",
            output=getattr(args, "output", None), video=getattr(args, "video", False), **options,
        )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped.")
    except (FileExistsError, FileNotFoundError, ValueError, RuntimeError) as exc:
        sys.exit(f"Error: {exc}")
