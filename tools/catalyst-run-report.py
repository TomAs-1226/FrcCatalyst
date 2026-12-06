#!/usr/bin/env python3
"""Read Catalyst run reports and say what went wrong.

The robot program writes one JSON file per run (CatalystRunReport): which opmodes ran, how the
loop kept time, and every failure the library isolated instead of crashing. This reads them.

    python tools/catalyst-run-report.py                    # the newest run in ./catalyst-runs
    python tools/catalyst-run-report.py path/to/runs       # the newest run in that directory
    python tools/catalyst-run-report.py run-....json       # that run
    python tools/catalyst-run-report.py runs --all         # every run, bugs grouped across runs
    python tools/catalyst-run-report.py runs --all --json  # the same, as JSON for a program

On a Systemcore the files are in /home/systemcore/catalyst/runs; copy that directory off the robot
and point this at the copy.

Exit status: 0 when no bugs were found, 1 when there were, 2 when there was nothing to read. A
script or an agent can therefore ask "did anything go wrong?" without parsing the output.

Standard library only.
"""

import argparse
import json
import sys
from pathlib import Path

SCHEMA = 1
KIND = "catalyst-run-report"

# Frames from these are the machinery a failure passed through, not where the mistake is.
NOT_TEAM_CODE = ("java.", "jdk.", "sun.", "org.wpilib.", "com.ctre.", "frc.lib.catalyst.", "org.junit.")


def load(path):
    """One report, or None with a reason when the file is not one."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return None, f"{path}: cannot be read ({error})"
    if not isinstance(data, dict) or data.get("kind") != KIND:
        return None, f"{path}: not a Catalyst run report"
    if data.get("schema", 0) > SCHEMA:
        return None, f"{path}: schema {data.get('schema')} is newer than this tool reads ({SCHEMA})"
    data["_file"] = str(path)
    return data, None


def find(target, everything):
    """The report files to read for `target`, oldest first."""
    target = Path(target)
    if target.is_file():
        return [target]
    if target.is_dir():
        runs = sorted(target.glob("run-*.json"))
        return runs if everything else runs[-1:]
    return []


def where(bug):
    """The first stack frame in the team's own code, else the first frame at all."""
    stack = bug.get("stack") or []
    for frame in stack:
        if not frame.startswith(NOT_TEAM_CODE):
            return frame
    return stack[0] if stack else ""


def group(reports):
    """Bugs across runs, keyed by signature, most widespread first."""
    found = {}
    for report in reports:
        run_id = report.get("run", {}).get("id", "")
        for bug in report.get("bugs", []):
            key = bug.get("signature") or f"{bug.get('unit')}|{bug.get('exception')}|{bug.get('message')}"
            entry = found.setdefault(key, {
                "signature": key,
                "unit": bug.get("unit", ""),
                "kind": bug.get("kind", ""),
                "exception": bug.get("exception", ""),
                "message": bug.get("message", ""),
                "fallback": bug.get("fallback", ""),
                "where": where(bug),
                "stack": bug.get("stack") or [],
                "count": 0,
                "runs": [],
                "whileEnabled": False,
            })
            entry["count"] += int(bug.get("count", 0))
            entry["runs"].append(run_id)
            entry["whileEnabled"] = entry["whileEnabled"] or bool(bug.get("enabled"))
            entry["lastMessage"] = bug.get("lastMessage", "")
    return sorted(found.values(), key=lambda b: (-len(b["runs"]), -b["count"], b["unit"]))


def diagnosis(reports):
    """Everything a caller needs, as plain data."""
    bugs = group(reports)
    worst_loop = max((r.get("loop", {}).get("maxMs", 0) or 0 for r in reports), default=0)
    overruns = sum(int(r.get("loop", {}).get("overruns", 0) or 0) for r in reports)
    return {
        "kind": "catalyst-run-diagnosis",
        "schema": SCHEMA,
        "verdict": "bugs" if bugs else "clean",
        "runs": [
            {
                "id": r.get("run", {}).get("id", ""),
                "file": r.get("_file", ""),
                "startedUtc": r.get("run", {}).get("startedUtc", ""),
                "library": r.get("run", {}).get("library", ""),
                "uptimeSeconds": r.get("run", {}).get("uptimeSeconds", 0),
                "opModes": [m.get("name", "") for m in r.get("opModes", [])],
                "bugs": len(r.get("bugs", [])),
                "failures": r.get("summary", {}).get("failures", 0),
                "loopMaxMs": r.get("loop", {}).get("maxMs", 0),
                "loopOverruns": r.get("loop", {}).get("overruns", 0),
                "notes": r.get("notes", {}),
            }
            for r in reports
        ],
        "bugs": bugs,
        "loop": {"worstMs": worst_loop, "overruns": overruns},
    }


def render(result, out):
    runs = result["runs"]
    bugs = result["bugs"]
    if len(runs) == 1:
        run = runs[0]
        out.write(f"Run {run['id']}  ({run['file']})\n")
        out.write(f"  started {run['startedUtc']}, ran {run['uptimeSeconds']:.0f} s, Catalyst {run['library'] or 'unknown'}\n")
        out.write(f"  opmodes: {', '.join(run['opModes']) or 'none'}\n")
        for key, value in (run["notes"] or {}).items():
            out.write(f"  {key}: {value}\n")
    else:
        out.write(f"{len(runs)} runs, {runs[0]['id']} to {runs[-1]['id']}\n")
        with_bugs = sum(1 for r in runs if r["bugs"])
        out.write(f"  {with_bugs} of them had bugs\n")
    loop = result["loop"]
    out.write(f"  loop: worst {loop['worstMs']:.1f} ms, {loop['overruns']} overruns\n\n")

    if not bugs:
        out.write("No bugs: nothing was isolated or reported.\n")
        return
    out.write(f"{len(bugs)} bug{'s' if len(bugs) != 1 else ''}:\n\n")
    for index, bug in enumerate(bugs, 1):
        what = bug["exception"].rsplit(".", 1)[-1] if bug["exception"] else "reported"
        out.write(f"{index}. {bug['unit']}: {what}\n")
        out.write(f"   {bug['message']}\n")
        seen = f"{bug['count']} time{'s' if bug['count'] != 1 else ''}"
        if len(runs) > 1:
            seen += f" over {len(bug['runs'])} of {len(runs)} runs"
        seen += ", while enabled" if bug["whileEnabled"] else ", only while disabled"
        out.write(f"   seen {seen}\n")
        if bug["where"]:
            out.write(f"   at {bug['where']}\n")
        if bug["fallback"]:
            out.write(f"   the robot kept running: {bug['fallback']}\n")
        out.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Read Catalyst run reports and say what went wrong.")
    parser.add_argument("target", nargs="?", default="catalyst-runs",
                        help="a run file, or a directory of them (default: ./catalyst-runs)")
    parser.add_argument("--all", action="store_true", help="read every run in the directory, not only the newest")
    parser.add_argument("--json", action="store_true", help="print the diagnosis as JSON")
    args = parser.parse_args(argv)

    files = find(args.target, args.all)
    reports = []
    problems = []
    for path in files:
        report, problem = load(path)
        if report is not None:
            reports.append(report)
        else:
            problems.append(problem)
    for problem in problems:
        print(problem, file=sys.stderr)
    if not reports:
        if not files:
            print(f"no run reports at {args.target}", file=sys.stderr)
        return 2

    result = diagnosis(reports)
    if args.json:
        json.dump(result, sys.stdout, indent=2)
        sys.stdout.write("\n")
    else:
        render(result, sys.stdout)
    return 1 if result["bugs"] else 0


if __name__ == "__main__":
    sys.exit(main())
