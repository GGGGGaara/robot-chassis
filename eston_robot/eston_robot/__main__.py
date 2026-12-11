"""Command-line tools for the Estun mobile chassis."""
import argparse
import ipaddress
import json

from .base import simulate
from .robokit import DEFAULT_QUERIES, REQUESTS, query_status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("base-sim", help="simulate a chassis command and watchdog stop")
    status = commands.add_parser("base-status", help="read SEER RoboKit chassis status")
    status.add_argument("--host", required=True, type=ipaddress.IPv4Address)
    status.add_argument("--bind", type=ipaddress.IPv4Address)
    status.add_argument("--query", choices=REQUESTS, action="append")
    args = parser.parse_args()

    try:
        if args.command == "base-sim":
            result = simulate()
        else:
            result = query_status(
                str(args.host), str(args.bind) if args.bind else None,
                queries=args.query or DEFAULT_QUERIES,
            )
    except (OSError, ValueError, OverflowError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
