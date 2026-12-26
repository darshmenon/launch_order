# launch_order

Finds ROS 2 nodes that start before the nodes, topics, services or lifecycle
states they depend on. It reads a Python launch file or a saved launch log, so
no ROS installation or running graph is needed. Python 3.10+, standard library
only.

## Install

```bash
pip install git+https://github.com/darshmenon/launch_order
launch_order --help
```

## Try it

```bash
# the samples are in the repository: run these from a checkout
launch_order samples/sample_launch.py --deps samples/deps.json
launch_order samples/sample.log --deps samples/deps.json
```

```
ERROR: line 5: dashboard started before node:fleet_monitor (no provider was running yet)
ERROR: line 16: goal_sender started before state:bt_navigator=active (bt_navigator became active only later)
2 error(s), 0 warning(s)
```

To check your own system, save the console output and pass it in place of the
sample:

```bash
ros2 launch my_pkg bringup.launch.py 2>&1 | tee run.log
```

The `launch.log` under `~/.ros/log/` also works, but it leaves out the output of
nodes set to `output='screen'`, so lifecycle states may be missing from it.

For CI, add `--json` to print one JSON object (`findings` with `level` and
`message`, the counts `errors`, `warnings` and `notes`, and `exit_status`)
instead of text. The exit status is the same.

```bash
launch_order bringup.launch.py --deps deps.json --json
```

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
| `activate_needs` | Same forms as `needs`, checked when a lifecycle manager activates the node |
| `process` | Process name in the log (`my_exec` or `my_exec-3`), if it cannot be matched to the node name |

## What the results mean

| Level | Launch file | Launch log |
|-------|-------------|------------|
| `ERROR` | The order is wrong, or the provider is missing | It did start too early in this run |
| `WARN` | Nothing guarantees the order; it may work by luck | not used |
| `NOTE` | Something the tool did not analyse | A listed node never started |

Exit status is 1 if there are errors (or warnings, with `--strict`), 2 for bad
input, and 0 otherwise. Check the notes before trusting a clean result.

## What is followed in launch files

- `TimerAction`, `GroupAction`, `OnProcessStart`, `OnProcessExit` and
  `OnStateTransition`.
- `IncludeLaunchDescription` of Python launch files. Packages are found through
  `AMENT_PREFIX_PATH` (source your workspace), or give
  `--package NAME=SHARE_DIR`.
- `ComposableNodeContainer` and `LoadComposableNodes`: components wait for their
  container and load one at a time, in list order.
- Lifecycle manager `node_names` order, for `activate_needs`.
- `IfCondition` and `UnlessCondition` on a `LaunchConfiguration`, a literal, or
  a `DeclareLaunchArgument` default. Values come from `DeclareLaunchArgument`
  defaults, `SetLaunchConfiguration` and `--arg NAME=VALUE` on the command line,
  and an action whose condition is false is left out. If the value is not
  known, the action is assumed to run and a `NOTE` says so.
- `OpaqueFunction` when the function is defined in the same file (or a lambda).
  Literal `return [...]` lists, `append`, `extend` and `+=` on a local list,
  `LaunchConfiguration('x').perform(context)`, and `if` tests that compare
  those values with literals are followed. Anything else (loops, other calls,
  `if` tests it cannot evaluate, functions from other modules) is reported as
  a `NOTE` and not guessed.

## Limits

- Launch files are read as syntax and never executed. XML and YAML launch
  files, and computed names or paths are not followed.
- Conditions other than `IfCondition` and `UnlessCondition` (for example
  `PythonExpression`), and `launch_arguments` passed to an included file, are
  not evaluated. If a node is defined twice, the first definition is used.
- In logs, a topic or service counts as available once its node's process has
  started or its component is loaded. Lifecycle states come from Nav2 lifecycle
  manager and bond messages.

## Tests

```bash
python3 -m unittest -v
```

## Credits

Inspired by the event handlers and timed actions of
[ROS 2 launch](https://github.com/ros2/launch) and
[launch_ros](https://github.com/ros2/launch_ros), and by the ordered bringup of
the [Nav2 lifecycle manager](https://github.com/ros-navigation/navigation2/tree/main/nav2_lifecycle_manager).
