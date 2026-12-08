"""Prepare the installed release's RunPlan and native environment for the Rust CLI."""
import argparse
import json
import os
from pathlib import Path

from lingtu.assembly.compile_plan import compile_profile_run_plan
from lingtu.real.switch import build_session_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot")
    parser.add_argument("profile", choices=("standard", "camera", "semantic"))
    parser.add_argument("--directory", type=Path, default=Path("/etc/lingtu/plans"))
    args = parser.parse_args()
    plan = compile_profile_run_plan(args.profile, "real", robot=args.robot)
    directory = args.directory.resolve() / plan.robot / args.profile
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "profile.json"
    values = build_session_environment(
        run_plan_path=path, plan=plan, product_session_id="prepared", profile=args.profile
    )
    temp = directory / ".environment.tmp"
    temp.write_text(json.dumps({"plan": plan.as_dict(), "environment": values}), encoding="utf-8")
    os.replace(temp, path)


if __name__ == "__main__":
    main()
