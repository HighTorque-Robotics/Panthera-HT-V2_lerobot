"""Offline SDK/configuration check. Never constructs a hardware device."""

import argparse
import json

from .bridge import Bridge


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk-root")
    parser.add_argument("--sdk-python")
    parser.add_argument("--param-path", default="robot_param/Follower.yaml")
    parser.add_argument("--left-param-path", help="Check a dual setup; --param-path denotes the right arm")
    args = parser.parse_args()
    paths = {"": args.param_path}
    if args.left_param_path:
        paths = {"left_": args.left_param_path, "right_": args.param_path}
    try:
        bridge = Bridge(args.sdk_root, args.sdk_python, paths)
    except (OSError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps({**bridge.info, "action_names": bridge.names}, indent=2))


if __name__ == "__main__":
    main()
