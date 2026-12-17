#!/usr/bin/env python3
"""Live robot: look at, point to, and greet a target placed in pib's base frame.

Solve each gesture offline first with ``--dry-run`` to print the motor angles.
"""

import argparse

from pib_sdk import Write
from pib_sdk.features.gestures import GestureError, greet, look_at, point_to


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="pib.local")
    parser.add_argument(
        "--target",
        nargs=3,
        type=float,
        default=[1000.0, -500.0, 300.0],
        help="target in base-frame millimetres (+X forward, +Y left, +Z up)",
    )
    parser.add_argument("--side", choices=("left", "right"), default="right")
    parser.add_argument("--point-style", choices=("straight_arm", "bent_arm"), default="bent_arm")
    parser.add_argument("--hand", choices=("index_finger", "open_hand"), default="index_finger")
    parser.add_argument("--greeting", choices=("wave", "shake_hands"), default="wave")
    parser.add_argument("--dry-run", action="store_true", help="solve and print only")
    args = parser.parse_args()

    gestures = []
    for label, solve in (
        ("look_at", lambda: look_at(args.target)),
        (
            "point_to",
            lambda: point_to(args.target, args.side, style=args.point_style, hand=args.hand),
        ),
        ("greet", lambda: greet(args.target, args.side, style=args.greeting)),
    ):
        try:
            gesture = solve()
        except GestureError as error:
            print(f"{label}: skipped ({error})")
            continue
        print(f"{label}: {len(gesture)} waypoint(s); target {gesture.target_deg}")
        gestures.append(gesture)

    if args.dry_run:
        return
    with Write(args.host) as writer:
        for gesture in gestures:
            if not gesture.play(writer):
                raise SystemExit(f"{gesture.name}: a move was rejected by the robot")


if __name__ == "__main__":
    main()
