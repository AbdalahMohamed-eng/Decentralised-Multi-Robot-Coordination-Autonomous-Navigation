# langrobot_cli

The `./langrobot` command: asks for or takes the number of robots, distance, formation, world and direction, checks them and starts the right script.
Guide: [docs/features/terminal.md](../../docs/features/terminal.md).

| File | Task |
|---|---|
| `config.py` | the values and their limits |
| `placement.py` | finds a start place with enough room |
| `commands.py` | settings to one command line |
| `ask.py` | the questions |
| `main.py` | options, output, exit codes |

No nodes, topics or ROS parameters. Test: `python3 -m pytest src/langrobot_cli/test`
