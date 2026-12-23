import json
import os
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO

import launch_order as lo

HERE = os.path.dirname(os.path.abspath(__file__))


def sample(name):
    return os.path.join(HERE, 'samples', name)


def levels(findings, level):
    return [f.message for f in findings if f.level == level]


def launch(body, deps):
    return lo.check_launch(f'LaunchDescription([{body}])', deps)


def node(name):
    return f'Node(executable="{name}")'


def timer(seconds, name):
    return f'TimerAction(period={seconds}, actions=[{node(name)}])'


NEEDS_A = {'b': {'needs': ['node:a']}}
NEEDS_ACTIVE = {'b': {'needs': ['state:a=active']}}
LOG_START = '[INFO] [{0}-{1}]: process started with pid [1]\n'


class SampleTests(unittest.TestCase):
    def setUp(self):
        self.deps = lo.load_deps(sample('deps.json'))

    def check(self, func, name):
        with open(sample(name)) as f:
            return func(f.read(), self.deps)

    def test_sample_launch(self):
        found = self.check(lo.check_launch, 'sample_launch.py')
        errors, warnings = levels(found, 'ERROR'), levels(found, 'WARN')
        self.assertEqual(len(errors), 1, errors)
        self.assertIn('dashboard', errors[0])
        self.assertEqual(sorted(w.split()[0] for w in warnings),
                         ['amcl', 'goal_sender'])
        self.assertEqual(levels(found, 'NOTE'), [])

    def test_sample_log(self):
        found = self.check(lo.check_log, 'sample.log')
        errors = levels(found, 'ERROR')
        self.assertEqual(len(errors), 2, errors)
        self.assertIn('dashboard started before node:fleet_monitor', errors[0])
        self.assertIn('bt_navigator became active only later', errors[1])


class LaunchTests(unittest.TestCase):
    def test_event_handler_orders_nodes(self):
        body = ('RegisterEventHandler(OnProcessStart(target_action=a, '
                f'on_start=[{node("b")}])), a')
        source = f'a = {node("a")}\nLaunchDescription([{body}])'
        self.assertEqual(lo.check_launch(source, NEEDS_A), [])

    def test_reverse_gate_is_an_error(self):
        source = (f'b = {node("b")}\nld = LaunchDescription()\nld.add_action(b)\n'
                  'ld.add_action(RegisterEventHandler(OnProcessExit('
                  f'target_action=b, on_exit=[{node("a")}])))')
        found = lo.check_launch(source, NEEDS_A)
        self.assertIn('only started after b', levels(found, 'ERROR')[0])

    def test_timers(self):
        self.assertEqual(launch(f'{node("a")}, {timer(1, "b")}', NEEDS_A), [])
        found = launch(f'{timer(1, "a")}, {node("b")}', NEEDS_A)
        self.assertEqual(len(levels(found, 'ERROR')), 1)

    def test_missing_provider(self):
        found = launch(node('b'), NEEDS_A)
        self.assertIn('not launched', levels(found, 'ERROR')[0])

    def test_nothing_activates_provider(self):
        found = launch(f'{node("a")}, {node("b")}', NEEDS_ACTIVE)
        self.assertIn('nothing makes it active', levels(found, 'ERROR')[0])

    def test_autostart_off_only_when_literal(self):
        for value, expected in (('False', True),
                                ('LaunchConfiguration("autostart")', False)):
            manager = ('Node(executable="lifecycle_manager", parameters=[{'
                       f'"autostart": {value}, "node_names": ["a"]}}])')
            found = launch(f'{node("a")}, {node("b")}, {manager}', NEEDS_ACTIVE)
            self.assertEqual('autostart off' in found[0].message, expected)

    def test_unfollowed_include_is_reported(self):
        found = launch('IncludeLaunchDescription("x.launch.py")', NEEDS_A)
        self.assertEqual(len(levels(found, 'NOTE')), 1)


class LogTests(unittest.TestCase):
    def test_good_order(self):
        log = LOG_START.format('a', 1) + LOG_START.format('b', 2)
        self.assertEqual(lo.check_log(log, NEEDS_A), [])

    def test_provider_died_first(self):
        log = (LOG_START.format('a', 1) +
               '[ERROR] [a-1]: process has died [pid 1, exit code 1]\n' +
               LOG_START.format('b', 2))
        self.assertEqual(len(levels(lo.check_log(log, NEEDS_A), 'ERROR')), 1)

    def test_shared_executable_name_and_timestamp_prefix(self):
        deps = {'loc': {}, 'b': {'needs': ['node:loc']}}
        log = ('1700.1 ' + LOG_START.format('manager', 1) +
               '1700.2 [manager-1] [INFO] [1700.2] [loc]: hello\n' +
               '1700.3 ' + LOG_START.format('b', 2))
        self.assertEqual(lo.check_log(log, deps), [])


class CommandLineTests(unittest.TestCase):
    def run_main(self, *args):
        with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            return lo.main(list(args))

    def test_exit_codes(self):
        deps = sample('deps.json')
        self.assertEqual(self.run_main(sample('sample.log'), '-d', deps), 1)
        self.assertEqual(self.run_main('missing.log', '-d', deps), 2)

    def test_bad_need_is_rejected(self):
        with tempfile.NamedTemporaryFile('w', suffix='.json') as f:
            json.dump({'nodes': {'a': {'needs': ['state:b=running']}}}, f)
            f.flush()
            self.assertEqual(
                self.run_main(sample('sample.log'), '-d', f.name), 2)


if __name__ == '__main__':
    unittest.main()
