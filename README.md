# launch_order

Finds ROS 2 nodes that start before the nodes, topics, services or lifecycle
states they depend on. It reads a Python launch file or a saved launch log, so
no ROS installation or running graph is needed. Python 3.10+, standard library
only.

## Try it

```bash
python3 launch_order.py samples/sample_launch.py --deps samples/deps.json
python3 launch_order.py samples/sample.log --deps samples/deps.json
```

```
ERROR: line 5: dashboard started before node:fleet_monitor (no provider was running yet)
ERROR: line 16: goal_sender started before state:bt_navigator=active (bt_navigator became active only later)
2 error(s), 0 warning(s)
```

To check your own system, save the console output of `ros2 launch` (or use the
`launch.log` under `~/.ros/log/`) and pass it in place of the sample.

## Dependency file

The tool does not guess what a node needs. You list it:

```json
{
  "nodes": {
    "map_server": {"topics": ["/map"]},
    "amcl": {"needs": ["topic:/map"]},
    "goal_sender": {"needs": ["state:bt_navigator=active"]}
  }
}
```

| Key | Meaning |
|-----|---------|
| `topics`, `services` | What the node provides |
| `needs` | `node:NAME`, `topic:NAME`, `service:NAME`, `state:NODE=inactive` or `state:NODE=active` |
| `process` | Process name in the log (`my_exec` or `my_exec-3`), if it cannot be matched to the node name |

## What the results mean

| Level | Launch file | Launch log |
|-------|-------------|------------|
| `ERROR` | The order is wrong, or the provider is missing | It did start too early in this run |
| `WARN` | Nothing guarantees the order; it may work by luck | not used |
| `NOTE` | Something the tool did not analyse | A listed node never started |

Exit status is 1 if there are errors (or warnings, with `--strict`), 2 for bad
input, and 0 otherwise. Check the notes before trusting a clean result.

## Limits

- Launch files are read as syntax and never executed. Included launch files,
  composable nodes, `OpaqueFunction` and computed node names are not followed.
  Conditions are ignored: every action is assumed to run.
- Followed ordering: `TimerAction`, `GroupAction`, `OnProcessStart`,
  `OnProcessExit` and `OnStateTransition`.
- Needs are checked at process start, not at the moment a lifecycle node is
  activated.
- In logs, a topic or service counts as available once its node's process has
  started. Lifecycle states come from Nav2 lifecycle manager and bond messages.

## Tests

```bash
python3 -m unittest -v
```

## Credits

Inspired by the event handlers and timed actions of
[ROS 2 launch](https://github.com/ros2/launch) and
[launch_ros](https://github.com/ros2/launch_ros), and by the ordered bringup of
the [Nav2 lifecycle manager](https://github.com/ros-navigation/navigation2/tree/main/nav2_lifecycle_manager).
