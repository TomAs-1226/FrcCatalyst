---
layout: default
title: Run Reports
parent: Advanced
nav_order: 14.2
---

# Run Reports
{: .no_toc }

One JSON file per run of the robot program, saying what happened in it, and a tool that reads them.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and `CatalystRunReport` is not in it. It builds only from the `next/2.x-major` branch.
>
> **Not yet run on a Systemcore.** The file format and the writer are covered by desktop tests
> (`CatalystRunReportTest`). The directory the report goes to on a Systemcore and the write timing there are
> untested.

This is one of three pieces of [Catalyst Core]({% link advanced/catalyst-core.md %}), the other two being the
loop kernel and [fault isolation]({% link advanced/fault-isolation.md %}).

## Why it exists

[Fault isolation]({% link advanced/fault-isolation.md %}) keeps a robot driving through a failure, which also
makes the failure easy to miss. A run report is the other half: the run leaves a record that a person, the
reader tool, or an agent asked "why did the robot misbehave?" can read after the match, without reading a
log.

## What it records

`CatalystOpMode` starts the report by itself when the first opmode starts. A robot program with its own main
loop calls `CatalystRunReport.start()` once; calling it again does nothing.

The report holds:

- which opmodes ran, and when;
- how the loop kept time (`CatalystCore.loopStats()`: average, worst, and overruns past 30 ms);
- every bug [`CatalystFaults`]({% link advanced/fault-isolation.md %}) isolated or was told about;
- the most recent health events (up to 100);
- any notes you add.

### Where it goes

| Where the program runs | Directory |
|---|---|
| A Systemcore (the directory `/home/systemcore` exists) | `/home/systemcore/catalyst/runs/` |
| Anywhere else | `catalyst-runs/` under the working directory |
| Either, if the system property is set | The value of `-Dcatalyst.runs.dir=<path>` (`CatalystRunReport.DIRECTORY_PROPERTY`) |

Files are named `run-<UTC time>-<three hex digits>.json`, for example `run-20261205-141530-a3f.json`. The
names sort by time. The newest `CatalystRunReport.KEEP_RUNS` (30) are kept; older ones are deleted when a
run starts.

`CatalystRunReport.setEnabled(false)`, called before the run starts, switches the files off. `snapshot()` and
`json()` still work. `file()` is the path this run writes to, or `null` before it has started, and
`isActive()` says whether it has.

### When it is written

The file is written:

- when an opmode ends;
- shortly after a bug appears or recurs, and never more often than once every 5 seconds, so a bug that
  recurs every loop is cheap;
- when the program shuts down.

Every write is from a background thread, so the robot loop never waits on the disk. Each write replaces the
whole file, through a temporary file and a move, so a robot that is powered off mid-match leaves the last
complete report rather than half of one. A full or missing disk is reported once on standard error and does
not become a robot problem. `saveNow()` writes on the calling thread, for a test or a program about to exit;
robot loop code should use `save()`, which only asks.

### The schema

Schema 1 (`CatalystRunReport.SCHEMA`):

```
{
  "kind": "catalyst-run-report", "schema": 1,
  "run":     { "id", "startedUtc", "writtenUtc", "uptimeSeconds", "library", "java", "simulation" },
  "summary": { "verdict": "clean" | "bugs", "bugs", "failures", "loopOverruns" },
  "loop":    { "loops", "averageMs", "maxMs", "overruns", "overrunThresholdMs" },
  "opModes": [ { "name", "startSeconds", "endSeconds", "loops", "failures" } ],
  "bugs":    [ { "unit", "kind", "exception", "message", "lastMessage", "fallback", "count",
                 "firstSeconds", "lastSeconds", "firstLoop", "enabled", "signature", "stack" } ],
  "health":  [ { "timestamp", "subsystem", "id", "severity", "kind", "detail" } ],
  "notes":   { ... whatever note(key, value) was given ... }
}
```

- Times in `opModes` and `bugs` are seconds since the program started. An opmode still running has an
  `endSeconds` of `null`.
- `summary.bugs` is the number of distinct bugs (units that failed); `summary.failures` is the total number of
  isolated failures.
- `loop` counts the time from one loop's start to the next. A gap of half a second or more is the program
  being paused or not looping, not a slow loop, and is not counted.
- A bug's `signature` is the same in every run the bug appears in. The schema number changes only when a
  reader written for the old one would break.
- `library` is `CatalystVersion.describe()`. `simulation` is whether the program is running in simulation.

The fields of a bug are the same as `CatalystFaults.Bug`; see [Fault Isolation]({% link advanced/fault-isolation.md %}#the-bug-record).

### Notes

Put a fact about the run in the report, such as the event, the match number or the battery that was in:

```java
CatalystRunReport.note("event", "Houston");
CatalystRunReport.note("match", 42);
CatalystRunReport.note("battery", "B7");
```

A value should be text, a number or a boolean; anything else is stored as its `toString()`. Notes appear in
the `notes` object and are printed by the reader tool.

## The reader tool: `tools/catalyst-run-report.py`

A Python script that reads run reports and says what went wrong. It uses the standard library only. It is in
the library repository's `tools/` directory; on a Systemcore the files are in
`/home/systemcore/catalyst/runs`, so copy that directory off the robot and point the tool at the copy.

The [Systemcore agent]({% link advanced/systemcore.md %}#running-catalyst-on-the-systemcore-itself) serves
them over HTTP from catalyst-agent 2.1.0, which is part of Horizon and not released (the released 2.0.1 line
ships agent 2.0.3): `/api/runs` lists every report newest first with its verdict, `/api/runs/<name>` is one
report, `/api/runs/latest` the newest, and `/api/system` carries the newest run's summary as `lastRun`.

```
python tools/catalyst-run-report.py                    # the newest run in ./catalyst-runs
python tools/catalyst-run-report.py path/to/runs       # the newest run in that directory
python tools/catalyst-run-report.py run-....json       # that run
python tools/catalyst-run-report.py runs --all         # every run, bugs grouped across runs
python tools/catalyst-run-report.py runs --all --json  # the same, as JSON for a program
```

| Argument | Meaning |
|---|---|
| `target` | A run file, or a directory of them. Default `catalyst-runs` in the current directory. |
| `--all` | Read every `run-*.json` in the directory, not only the newest. |
| `--json` | Print the diagnosis as JSON (`"kind": "catalyst-run-diagnosis"`) instead of text. |

### What it prints

For one run: the run id and file, when it started and how long it ran, the Catalyst version, the opmodes, the
notes, and the loop's worst time and overrun count. Then, for each bug, the unit and the exception's short
name, the message, how many times it was seen and whether that was while enabled, the first stack frame in
your own code, and what the robot did instead.

With `--all`, the same bug across runs is grouped by its signature and listed most widespread first, with
"seen N times over X of Y runs".

The "at" line skips frames that start with `java.`, `jdk.`, `sun.`, `org.wpilib.`, `com.ctre.`,
`frc.lib.catalyst.` and `org.junit.`, because those are the machinery a failure passed through. If every
frame is machinery it prints the first frame.

A run with no bugs prints `No bugs: nothing was isolated or reported.`

### Exit status

| Exit status | Meaning |
|---|---|
| 0 | No bugs were found. |
| 1 | There were bugs. |
| 2 | There was nothing to read: no files at the target, or none of them was a Catalyst run report. |

A script or an agent can therefore ask "did anything go wrong?" without parsing the output:

```
python tools/catalyst-run-report.py catalyst-runs --all || echo "look at the report"
```

A file that cannot be read, is not a run report, or has a newer schema than the tool knows (it reads schema
1) is skipped with a message on standard error, and the rest are still read.

## What it does not tell you

A clean report means nothing was **isolated or reported**. It does not mean nothing went wrong: a failure in
code outside the guarded entry points (see [what is not isolated]({% link advanced/fault-isolation.md %}#what-is-isolated-and-what-is-not)) never
reaches it, and a program that was killed before its first write leaves no file.

## See also

- [Fault Isolation]({% link advanced/fault-isolation.md %}): where the bugs come from.
- [Catalyst Core]({% link advanced/catalyst-core.md %}): the loop timing in `loop`.
