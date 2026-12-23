# Branch `feature/terminal`

One command, `./langrobot`, starts everything: it asks for the number of robots, the distance, the formation and the hall. The branch also brings the installer and the
automatic checks on GitHub. Builds on `feature/leader-direction`.

## What is new

| Part | Content |
|---|---|
| `langrobot`, `src/langrobot_cli` | the command and its checks |
| `install.sh` | installs the missing Ubuntu packages and builds the project |
| `.github/workflows/ci.yml` | on every push to `main`: code style, installation on a fresh Ubuntu 22.04, all offline tests |
| `tools/make_reference.py` | writes the list of all nodes, topics and parameters |
| `docs/system-design.md`, `docs/install.md`, `docs/reference/` | system design, installation, reference |

## Install

```bash
./install.sh
```

It shows what is missing and asks before it installs anything. Only look:

```bash
./install.sh --check
```

## Use

With questions:

```bash
./langrobot
```

Without questions, with Gazebo and RViz open:

```bash
./langrobot explore --robots 7 --distance 0.8 --formation wedge --world warehouse --watch
```

| Command | What it does | Gazebo |
|---|---|---|
| `explore` | the team divides a hall and maps it | yes |
| `preview` | the same mission calculated, 1 to 5 minutes | no |
| `direction-test` | is the leader's cut the best one? | no |
| `assemble` | scattered robots drive into a formation | yes |
| `follow` | leader and six followers | yes |
| `list`, `doctor`, `test`, `build` | choices, installation check, tests, build | no |

`--dry-run` shows what would start and starts nothing.

## How it works

```mermaid
flowchart LR
  A[your values] --> B[config.py<br/>checks every value] --> C[placement.py<br/>finds a start place with room] --> D[commands.py<br/>makes one command] --> E[main.py<br/>starts it]
```

A wrong value gives one clear sentence and nothing starts. Exit codes: 0 done, 1 failed, 2 wrong input.

## Results

- The checks on GitHub passed on 2026-12-23: installation on a fresh Ubuntu 22.04, build and all offline tests.
- `explore` started a mission with seven LiDAR robots in Gazebo (`n7_clean_auto1`, 2026-12-23), see [leader-direction](leader-direction.md) for its result.
- `assemble` and `follow` have not been started in Gazebo through this command yet, only through their own scripts.

## Limits

GitHub cannot run Gazebo with seven robots, so a green check there says nothing about how the robots drive. Seven robots need a computer with eight cores and run at one
fifth of real time.

More: [all options](../features/terminal.md), [testing](../features/testing.md), [installation](../install.md), [system design](../system-design.md).
