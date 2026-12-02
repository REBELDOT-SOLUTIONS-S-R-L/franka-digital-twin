"""twinctl: command-line access to fr3_twin_commander (used by the fr3twin script).

  twinctl status            print the commander's status once
  twinctl mode <name>       switch the robot mode (idle, twin, freedrive) and wait for the outcome
  twinctl stop              stop and disarm (brakes a live follow)
"""

import argparse
import json
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Ctl:
    def __init__(self, ns: str):
        self.ns = ns
        self.node = rclpy.create_node("twinctl")
        self.status, self.status_time = None, 0.0
        self.node.create_subscription(String, f"{ns}/status", self._on_status, LATCHED)

    def _on_status(self, msg: String) -> None:
        self.status, self.status_time = json.loads(msg.data), time.monotonic()

    def wait(self, until, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if until():
                return True
        return False

    def fresh_status(self, timeout: float = 8.0) -> dict | None:  # discovering a new node can take seconds
        since = time.monotonic()
        self.wait(lambda: self.status is not None and self.status_time >= since, timeout)
        return self.status if self.status is not None and self.status_time >= since else None

    def call(self, service: str, timeout: float = 5.0) -> Trigger.Response | None:
        client = self.node.create_client(Trigger, f"{self.ns}/{service}")
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(Trigger.Request())
        self.wait(future.done, timeout)
        return future.result() if future.done() else None


def _print_status(st: dict) -> None:
    age = st.get("robot_state_age")
    print(f"mode:        {st.get('mode') or 'unknown'}" + (f" (switching to {st['mode_switching']})" if st.get("mode_switching") else ""))
    print(f"commander:   {st.get('state')}" + ("  [SIMULATION ONLY: cannot move the robot]" if st.get("dry_run") else "  [LIVE: can move the robot]"))
    print(f"arm control: fr3_arm_controller {st.get('controller_state') or 'unknown'}")
    print(f"joints:      " + ("none" if age is None else f"{age * 1000:.0f} ms old"))
    print(f"message:     {st.get('message')}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ns", default="/twin_commander")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("stop")
    m = sub.add_parser("mode")
    m.add_argument("name")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    ctl = Ctl(args.ns)
    code = 0
    try:
        st = ctl.fresh_status()
        if st is None:
            print(f"no status from {args.ns} (is the robot stack running? `fr3twin start`)", file=sys.stderr)
            code = 2
        elif args.cmd == "status":
            _print_status(st)
        elif args.cmd == "stop":
            res = ctl.call("stop")
            print(res.message if res else "no answer from the commander")
            code = 0 if res and res.success else 1
        elif args.cmd == "mode":
            args.name = {"follow": st.get("twin_mode") or "twin"}.get(args.name, args.name)  # earlier name
            modes = st.get("modes") or []
            if args.name not in modes:
                print(f"unknown mode {args.name!r}; available: {', '.join(modes)}", file=sys.stderr)
                code = 2
            else:
                res = ctl.call(f"mode/{args.name}")
                if res is None:
                    print("no answer from the commander", file=sys.stderr)
                    code = 1
                elif not res.success:
                    print(res.message, file=sys.stderr)
                    code = 1
                else:
                    print(res.message)
                    done = lambda: (ctl.status or {}).get("mode_switching") is None and ctl.status_time > 0  # noqa: E731
                    ctl.wait(lambda: (ctl.status or {}).get("mode_switching") is not None or (ctl.status or {}).get("mode") == args.name, 2.0)
                    ctl.wait(done, 8.0)
                    st = ctl.status or {}
                    if st.get("mode") == args.name:
                        print(f"mode: {args.name}")
                    else:
                        print(f"mode is {st.get('mode')}: {st.get('message')}", file=sys.stderr)
                        code = 1
    finally:
        ctl.node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
