"""Submit and inspect navigation goals over the Robonix Atlas gRPC path."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import grpc
import navigation_pb2 as messages
import robonix_contracts_pb2_grpc as contracts
from google.protobuf.json_format import MessageToDict
from robonix_api import ATLAS


NAVIGATE = "robonix/service/navigation/navigate"
TERMINAL_STATES = {"SUCCEEDED", "FAILED", "CANCELED"}


def finite(value: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise argparse.ArgumentTypeError("expected a finite number")
    return result


def nonnegative(value: str) -> float:
    result = finite(value)
    if result < 0:
        raise argparse.ArgumentTypeError("expected a nonnegative number")
    return result


def show(message) -> None:
    print(json.dumps(MessageToDict(message, preserving_proto_field_name=True,
                                  always_print_fields_with_no_presence=True)))


def rpc(provider_id, contract_id, stub, method, request, timeout=5.0):
    with ATLAS.connect_capability(
        consumer_id="gta-nav-cli",
        provider_id=provider_id,
        contract_id=contract_id,
        transport="grpc",
    ) as connection:
        with grpc.insecure_channel(connection.endpoint, options=[("grpc.enable_http_proxy", 0)]) as channel:
            return getattr(stub(channel), method)(request, timeout=timeout)


def get_status(provider_id, run_id, timeout=5.0):
    return rpc(provider_id, NAVIGATE + "/status", contracts.RobonixServiceNavigationNavigateStatusStub,
               "GetNavigationStatus", messages.GetNavigationStatus_Request(run_id=run_id), timeout)


def wait_for_status(provider_id, run_id, wait_seconds):
    deadline = time.monotonic() + wait_seconds
    while (remaining := deadline - time.monotonic()) > 0:
        status = get_status(provider_id, run_id, timeout=min(5.0, remaining))
        if not status.known or status.state in TERMINAL_STATES:
            show(status)
            return status.state
        time.sleep(min(0.2, max(0.0, deadline - time.monotonic())))
    raise TimeoutError(f"run {run_id} did not reach a terminal state within {wait_seconds:g} s")


def goal_request(x, y, yaw):
    request = messages.Navigate_Request()
    request.goal.header.frame_id = "map"
    stamp = time.time_ns()
    request.goal.header.stamp.sec, request.goal.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    request.goal.pose.position.x = x
    request.goal.pose.position.y = y
    request.goal.pose.orientation.z = math.sin(yaw / 2)
    request.goal.pose.orientation.w = math.cos(yaw / 2)
    return request


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--atlas", default=os.getenv("GTA_ATLAS"), help="GTA Atlas address, or set GTA_ATLAS")
    parser.add_argument("--provider", default=os.getenv("GTA_NAV_PROVIDER", ""), help="navigation provider ID")
    commands = parser.add_subparsers(dest="command", required=True)
    navigate = commands.add_parser("navigate", help="submit a map-frame goal")
    navigate.add_argument("x", type=finite)
    navigate.add_argument("y", type=finite)
    navigate.add_argument("yaw", type=finite, help="target yaw in radians")
    navigate.add_argument("--wait", type=nonnegative, default=0.0, help="seconds to wait for a terminal state")
    commands.add_parser("status", help="read a run's current state").add_argument("run_id")
    cancel = commands.add_parser("cancel", help="cancel a run")
    cancel.add_argument("run_id")
    cancel.add_argument("--wait", type=nonnegative, default=0.0, help="seconds to wait for a terminal state")
    args = parser.parse_args()
    if not args.atlas:
        parser.error("--atlas or GTA_ATLAS is required")
    os.environ["ROBONIX_ATLAS"] = args.atlas

    try:
        suffix = {"navigate": "", "status": "/status", "cancel": "/cancel"}[args.command]
        provider = ATLAS.find_unique_capability(
            contract_id=NAVIGATE + suffix, provider_id=args.provider, transport="grpc",
        ).provider_id
        if args.command == "status":
            status = get_status(provider, args.run_id)
            show(status)
            return 0 if status.known else 1
        if args.command == "navigate":
            response = rpc(provider, NAVIGATE, contracts.RobonixServiceNavigationNavigateStub,
                           "Navigate", goal_request(args.x, args.y, args.yaw))
            run_id = response.run_id
            expected = "SUCCEEDED"
        else:
            run_id = args.run_id
            response = rpc(provider, NAVIGATE + "/cancel", contracts.RobonixServiceNavigationNavigateCancelStub,
                           "CancelNavigation", messages.CancelNavigation_Request(run_id=run_id))
            expected = "CANCELED"
        show(response)
        if not response.accepted or not run_id:
            return 1
        if args.wait:
            return 0 if wait_for_status(provider, run_id, args.wait) == expected else 1
        return 0
    except TimeoutError as exc:
        print(exc, file=sys.stderr)
        return 124
    except (grpc.RpcError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
