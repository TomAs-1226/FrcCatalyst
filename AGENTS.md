# AGENTS.md: FrcCatalyst

Instructions for AI coding agents working in this repo: Claude, and whatever model runs when Claude
isn't available. For humans, `README.md` and `CONTRIBUTING.md` are the guides.

The shared method for every repo here — the commands, the push rules, which model does what — lives
in `~/dev/devtools/AGENTS.md`. This file is what is true about *this* repo.

## What this is

FrcCatalyst is an FRC robot library in Java: pre-built mechanisms, hardware wrappers, Physics Core
and autonomy for CTRE Phoenix 6 on WPILib. A change here reaches every robot that builds against it,
and the library's own tests are the gate.

| Path | What it is |
|---|---|
| `src/` | The library and its tests |
| `example/` | Example robot code |
| `agent/` | The **on-robot Systemcore service**, packaged as an `.ipk`. Not AI configuration |
| `docs/` | The documentation website, including the browser tools and the published vendordep |
| `tools/catalyst-versions.py` | Prints the live version map: tags, branches, Maven local builds traced to commits, JitPack, the published vendordeps |
| `tools/catalyst-run-report.py` | Reads the run reports a robot program writes (`CatalystRunReport`): bugs the library isolated instead of crashing, loop timing, opmodes. Exit 1 means bugs were found; `--json` for data |
| `DECISIONS.md` | What was decided about each reported API problem: fixed, kept as designed, not a bug, or deferred, with the reason. Read it before "fixing" an API oddity, and add to it when you decide one |
| `tools/check-handheld-contract.py` | Checks that every NetworkTables name the Catalyst Linux handheld reads is still published; the names are the table in `docs/advanced/catalyst-linux.md`. Exit 1 lists what went missing |

Generated or machine-local, don't edit: `build/`, `graphify-out/`, `ctre_sim/`, `vendordeps/`,
`networktables.json`.

## Three lines at once

Run `git branch --show-current` first, then `python tools/catalyst-versions.py --online` when you need
the live picture. `docs/versions.md` on `main` is the same map written for people.

| Line | Branch | Runs on | How it installs |
|---|---|---|---|
| **Horizon, 2.5.0** | `main` (and `next/2.x-major`) | Systemcore image 14, WPILib 2027 alpha-7, Phoenix 26.70.0-alpha-2, Java 25 | not released; source build only |
| **2.0.1, the released 2.x** | tag `v2.0.1` | the same stack | JitPack, through the `/beta/` vendordep |
| 1.x, the roboRIO line | `1.x` | roboRIO, WPILib 2026, Java 17 (1.12.0) | JitPack, through the stable vendordep |
| 2.0.0-alpha.5 | `systemcore-alpha6` | Systemcore image 13, WPILib 2027 alpha-6, Phoenix 26.50.0-alpha-1 | historical, **source build only**; folded into `main` |
| 2.0.0-rc.1 | `upgrade/alpha-7` | the same stack as `main` | frozen at its merge into `main`; nothing new lands on it |

**Horizon is the name of the line from 2.5.0, and it is `main` since 2026-12-08.** It is the 2.x line
carried on, not a fork: `main` moved forward to it with no merge. 2.5.0 is not released, so the vendordeps
stay at 2.0.1 and every Horizon page says so; 2.0.1's source is the `v2.0.1` tag. Release 2.5.0 only after
`docs/testing/qualifying-2-5.md` has passed on a robot.

**From 2.0.0 (2026-11-05) `main` is the 2.x line**; the roboRIO line moved to branch `1.x`. 2.0.0 was
released then, but the platform under it (WPILib 2027 alpha-7, Systemcore OS beta 14,
Phoenix alpha) is still prerelease, and desktop tests are not on-robot qualification.

**The alpha-7 line can drive a CTRE robot as of 2026-09-18.** Every doc in this repo used to say it
could not, and that was true for eleven days: there was no Phoenix for WPILib alpha-7. CTRE published
26.70.0-alpha-2 on 2026-09-18 and this line moved to it. **It requires 26.70.x device firmware** —
every TalonFX, CANcoder and Pigeon has to be re-flashed, which is why moving a robot between the two
2.x lines is an afternoon and not a `git checkout`.

`systemcore-alpha6` was merged into `upgrade/alpha-7` on 2026-09-25, so the two 2.x lines were one
again, and `upgrade/alpha-7` then became `main`. The alpha-6 branch stays readable for a robot that
is still on image 13, but nothing new lands on it: the fork was maintained by cherry-picking for two
weeks, which is how the docs tooling ended up on one side and the WPILib upgrade on the other.

- **A version names one build.** Never publish a second build under a version that already exists.
  `devtools release FrcCatalyst <version>` does the bump, the CHANGELOG date, the checks, the commit
  and the tag in one step, and stops before pushing.
- **The 2.x API is not the 1.x API** most training data describes. It targets WPILib 2027 and
  Commands v3: no `SubsystemBase`, no `CommandScheduler.getInstance()`, `ChassisSpeeds` is
  `ChassisVelocities`, `Timer.getFPGATimestamp()` is `Timer.getTimestamp()`. Confirm every name
  against `src/` on the current branch.

## Build and test

Use the toolchain wrapper, which picks the JDK from the branch's `build.gradle`:

```
python C:/Users/yu_th/dev/devtools/devtools.py gradle -- build
```

There is no `java` on PATH, and the ambient `JAVA_HOME` is JDK 21, which fits neither line (1.x needs
the WPILib 2026 JDK 17; 2.x needs Adoptium 25). Trust gradle's exit status: a failed run leaves the
previous run's `build/test-results` in place. Running 2.x robot code also needs two JVM flags; see the
README section "Catalyst 2.x needs two JVM flags".

## Docs site (`docs/`)

Jekyll, with the just-the-docs remote theme. `docs/` is the site root.

- **Publishing.** `.github/workflows/docs.yml` on `main` builds one GitHub Pages deployment: `main`'s
  `docs/` at the root, the same docs again under `/beta/` (old links keep working), and the `1.x`
  branch's `docs/` under `/v1/`. Docs on any other branch, including `systemcore-alpha6` and
  `upgrade/alpha-7`, are not published until they reach `main` or `1.x`. The workflow file is the
  authority; read it before changing anything about publishing.
- **Nav and titles** come from front matter (`title`, `nav_order`, `parent`, `has_children`). Every
  page needs a `title`: CatalystApp bundles all `.md` under `docs/` into its MCP server by it.
- **Links.** `{% link %}` resolves against `docs/`: `{% link advanced/foo.md %}`, never
  `{% link docs/advanced/foo.md %}`.
- **Per-branch config.** `_config.yml` differs by branch (`baseurl`, title, aux links). Never copy it
  between branches, and leave the pinned `mermaid.version` alone.

**Never move or rename these:**

- `docs/vendordep/FrcCatalyst.json`. Every robot project fetches it by URL, and its `jsonUrl` must
  name the address that line's robots already use: `/beta/vendordep/` on `main` (2.x), the stable
  `/vendordep/` path on `1.x`.
- `docs/tools/<tool>/index.html`. CatalystApp copies these by folder name (`npm run sync-tools`).
- `docs/_includes/` and `docs/assets/`.

**Both vendordeps stay at their old addresses.** The 2.x one is served at
`https://tomas-1226.github.io/FrcCatalyst/beta/vendordep/FrcCatalyst.json` and installs 2.0.0; the
roboRIO one at `.../FrcCatalyst/vendordep/FrcCatalyst.json` still installs 1.12.0. Moving either
strands the robots that already point at it, and `docs.yml` checks both after building.

**The published vendordep names a version that can actually be installed**: the newest tag JitPack
has built. On the alpha-6 line JitPack can build nothing, so it deliberately stayed at
`v2.0.0-alpha.1` — the last tag it could build. If the vendordep ever lags the library,
`docs/getting-started/installation.md` has to say which version it really installs, in the form
`docs/tools/versions.test.mjs` checks; that test enforces the rule.

**Before finishing docs work:** run `node --test "docs/tools/**/*.test.mjs"`, and grep the repo for
any path you moved.

## Writing rules

- **Describe what the code on this branch does.** Never present a feature as installable in a version
  that can't install it.
- **`CHANGELOG.md` follows Keep a Changelog**: `## [x.y.z] — YYYY-MM-DD — title`, then Added /
  Changed / Fixed. Entries explain why, with measured numbers where there are any.
- **`CONTRIBUTING.md` describes the 2.x setup** (Java 25, WPILib 2027 alpha-7); keep it in step when the stack moves.
- **Public class names and telemetry keys are API.** Robots depend on them; don't rename them as
  cleanup.
- **Encoding.** UTF-8 without a BOM, with `—`, `·` and `←` throughout. Use an editor tool; Windows
  PowerShell 5.1 corrupts them both ways.

## Git

- Don't commit, push, tag or release unless the user asked in this session.
- `origin` carries two push URLs, GitHub and the self-hosted Forgejo, so one `git push` reaches both.
  Forgejo is often unreachable; `devtools mirror` catches it up afterwards.
- A release is not done when the tag is pushed — it is done when JitPack serves the pom. JitPack
  caches failures, so a failed build is fixed by cutting the next version, never by retrying.

## If you are a fallback model

Fine to take on: reorganizing and rewriting docs pages, nav and link fixes, CHANGELOG drafts.

Stop and leave notes for Claude on: anything in `src/` or `agent/`, robot safety, the vendordep, CI
workflows, and releases.
