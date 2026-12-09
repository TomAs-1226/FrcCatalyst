# Catalyst Agent

An optional package that runs **on the Systemcore** and answers the questions NetworkTables cannot.

Systemcore publishes a summary of itself and Catalyst mirrors it under `/Catalyst/Systemcore/`, so
Console shows processor, memory, storage, temperature, power, flash wear and per-bus CAN with no
extra software. That covers most of what a pit crew needs.

What it does not cover is the detail behind a number that has gone the wrong way:

| The summary says | The agent answers |
|---|---|
| the processor is at 92% | which of the four cores, and which process |
| storage is at 94% | what is using it, per directory |
| CAN utilisation is 30% | whether the bus is dropping frames or restarting |
| *(nothing)* | how many times the robot program has restarted, and what it printed |
| *(nothing)* | which OS build this machine is on, and how long it has been up |
| a camera is "connected" | whether each Limelight is talking to the robot program, and how hot it is |

All of it is already in `/proc` and `/sys`. The agent serves it over HTTP so Console can ask.

> **Version 2.1.0 is part of Catalyst Horizon (2.5.0), which is not released.** The match-log and
> run-report routes below (`/api/logs`, `/api/logs/<name>`, `/api/runs`, `/api/runs/<name>`) and the
> `routes` list in `/api/health` are new in 2.1.0 and build only from the `next/2.x-major` branch. The
> released 2.0.1 line ships catalyst-agent 2.0.3, which has none of them.

## The robot program

`/api/robot` is how the robot program itself is doing, read from systemd rather than from the
program, so it still answers after a crash: the unit (`robot.service`), its `state` and `subState`,
how many times it has `restarts`, `runningForSeconds`, `memoryBytes`, `pid`, and `log`, the tail of
its journal, newest last. It is also part of `/api/system` as `robotProgram`.

## Motor history

`/api/motor-history` is the robot program's `catalyst/motor-history.json` exactly as it is on
disk - what every motor has been through, by serial number (see the library's *Motor history*
page). `/api/motor-history.csv` is one row per device with the totals, for a spreadsheet. The
`/api/system` snapshot carries a summary of it (`motorHistory`) that the Console shows. The path
can be moved with the `CATALYST_MOTOR_HISTORY` environment variable. Like everything here, it is
read-only: the robot program owns the file.

## Match logs

`/api/logs` lists every `.wpilog` the robot program has written, newest first: `name`, `bytes`,
`modifiedAt` and the folder it is in. `/api/logs/<name>` serves one. It looks in `/U/logs` and
`/V/logs` (a USB stick) and then `/home/systemcore/logs`, which is where `DataLogManager` writes; a
name in two of them is served from the first. `CATALYST_LOG_DIRS` (separated by `:`) changes the list.

Catalyst Linux on the handheld pulls every log over the Ethernet cable between matches, and a cable
is pulled out mid-copy all the time, so a log is served in parts: `Range: bytes=N-` answers `206`
with the rest from byte N, `416` when the client already has it all, and a plain request gets the
whole file. A log still being written is served up to its size when the request arrived, and the
next pull takes the rest. Only a plain `.wpilog` name in one of those folders is served: no
separators, no leading dot, no symbolic links.

## Run reports

`/api/runs` lists the run reports the library writes from 2.5.0 (`CatalystRunReport`, in
`/home/systemcore/catalyst/runs`, or `CATALYST_RUNS_DIR`), newest first, each with its verdict, bug
and failure counts, loop overruns and opmodes, so a client can say "two bugs last match" without
fetching every file. `/api/runs/<name>` is one report as the robot program wrote it, and
`/api/runs/latest` the newest. `/api/system` carries the newest run's summary as `lastRun`. A report
that does not parse is listed with its error rather than left out.

## What this agent offers

`/api/health` is cheap and answers `version`, `readOnly: true`, and `routes`: every route this agent
serves, with the version of its reply's shape. A client checks for a route there instead of taking a
404 to mean an old agent; a route's number goes up only when a reader written for the old shape would
misread the new one. `test_agent.py` asks every listed route and fails on one that does not answer.

## Building and installing

```bash
cd agent
./build.sh                  # produces catalyst-agent_2.1.0.ipk (agent/control/control)
./build.sh --check          # verify a package without rebuilding it
```

Install it through the Systemcore web UI's package manager, or with `opkg install` over SSH. It
registers itself as an auto-start service on port 9010; Console finds it on its own.

The build sets every file mode and owner explicitly rather than reading them off the build host, so
the package is the same bytes whether it was built on Linux, macOS or Windows. That matters more
than it sounds: `ExecStart` names `catalyst_agent.py` directly, and a Windows build that lost the
executable bit produces a service that fails at boot with `203/EXEC` — an error naming the file and
saying nothing about why. Every build ends by reading its own output back and checking exactly that
class of thing.

## Cameras

`/api/cameras` is the Systemcore vision aggregator's camera list (`:4810/api/cameras` on the
device - every Limelight it discovered, the alias addresses it gave each one on each interface,
and whether the camera holds a NetworkTables session with the robot program) joined with each
camera's own `/status` from its REST API on port 5807: temperature, CPU, frame rate, pipeline.
The join is by IP and is pure, so it is tested without a camera. Answers are held for two
seconds; the per-camera fetches run in parallel with a 0.6 s timeout each, because four
sequential timeouts would be a stall inside a poll that expects milliseconds. A camera that did
not answer still appears, marked `statusReachable: false` - hiding it would turn a slow camera into
an absent one.

It is also part of `/api/system`, so Console's existing poll gets it.

## What it does not do

**There are no endpoints that change anything.** Not an oversight — a stated boundary. Catalyst
Console is read-only by design, and an agent that could restart the robot program would put a
restart button one mis-click away from a driver during a match. Diagnosis and control are different
tools, and this is the diagnosis one. `test_agent.py` asserts that `do_GET` is the only handler, so
adding a `do_POST` later fails the tests and makes somebody argue for it.

It is also deliberately the lowest-priority thing on the machine: `Nice=10`, idle CPU and IO
scheduling. The service unit sets `ProtectSystem=full`, which makes `/usr`, `/etc` and `/boot`
read-only to it, and `NoNewPrivileges`; past that, the agent writes nothing by design rather than by
restriction. The robot program runs at real-time priority
under PREEMPT_RT, and a diagnostic tool must never be the reason a match is lost.

## Cost

Sampled on request rather than on a timer, so an idle agent is an idle process. The one place it
blocks is the CPU and process sample, which needs two reads of `/proc/stat` a short interval apart —
that interval is 100 ms and it is the agent's entire cost. Console polls it every three seconds, and
only while somebody has the Systemcore page open.

## Tests

```bash
python agent/test_agent.py     # the parsing
python agent/test_build.py     # the packaging
```

`test_build.py` takes the built package apart, breaks one thing, and asserts the checker notices —
a missing payload, a lost executable bit, a CRLF shebang, files owned by the build user, members in
the wrong order. Every one of those installs without complaint and then does not work, which is why
none of them can be checked by building a good package and looking at it.

`test_agent.py` checks the parsing and read-only endpoint contract without a robot, and replays the
exact requests Catalyst Linux's handheld sends for logs, runs and health against a real server. They cover the Linux text formats that are easy to parse *almost* correctly: a command name
containing spaces in `/proc/stat`, which shifts every field after it; `/proc/meminfo` in kibibytes;
and `MemFree` versus `MemAvailable`, where using the first reports every healthy Linux machine as
nearly out of memory. Each of those produces a plausible wrong number rather than an error.
