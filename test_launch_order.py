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
        found = launch('IncludeLaunchDescription("x.launch.py")', {})
        self.assertIn('does not exist', levels(found, 'NOTE')[0])


class IncludeTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = tmp.name

    def write(self, name, body):
        path = os.path.join(self.dir, name)
        with open(path, 'w') as f:
            f.write(f'LaunchDescription([{body}])')
        return path

    def check(self, body, deps=NEEDS_A, **kw):
        path = self.write('top.launch.py', body)
        with open(path) as f:
            return lo.check_launch(f.read(), deps, path, **kw)

    def test_included_nodes_keep_the_timer(self):
        self.write('child.launch.py', node('a'))
        found = self.check(
            'TimerAction(period=3, actions=[IncludeLaunchDescription('
            'PythonLaunchDescriptionSource(os.path.join(os.path.dirname('
            f'__file__), "child.launch.py")))]), {node("b")}')
        self.assertIn('before a at 3s', levels(found, 'ERROR')[0])

    def test_package_share_path(self):
        self.write('child.launch.py', node('a'))
        include = ('IncludeLaunchDescription(PathJoinSubstitution('
                   '[FindPackageShare("demo"), "child.launch.py"]))')
        found = self.check(f'{include}, {node("b")}',
                           packages={'demo': self.dir})
        self.assertEqual([f.level for f in found], ['WARN'])

    def test_include_loop_stops(self):
        found = self.check('IncludeLaunchDescription(__file__)', {})
        self.assertIn('includes itself', levels(found, 'NOTE')[0])


def component(name):
    return f'ComposableNode(name="{name}", plugin="x::X")'


class ComposableTests(unittest.TestCase):
    def test_container_loads_in_list_order(self):
        for order, errors in (('ab', 0), ('ba', 1)):
            body = ', '.join(component(n) for n in order)
            found = launch('ComposableNodeContainer(name="box", '
                           f'composable_node_descriptions=[{body}])', NEEDS_A)
            self.assertEqual(len(levels(found, 'ERROR')), errors, order)
            self.assertEqual(levels(found, 'WARN'), [])

    def test_load_into_named_container(self):
        body = ('Node(executable="c", name="box"), LoadComposableNodes('
                'target_container="/ns/box", '
                f'composable_node_descriptions=[{component("b")}])')
        found = launch(body, {'b': {'needs': ['node:box']}})
        self.assertEqual(found, [])

    def test_log_components(self):
        loaded = ("[INFO] [launch_ros.actions.load_composable_nodes]: "
                  "Loaded node '/{}' in container '/box'\n")
        early = '[exe-1] [INFO] [1.0] [b]: hello\n'
        log = (LOG_START.format('exe', 1) + early +
               loaded.format('b') + loaded.format('a'))
        found = lo.check_log(log, NEEDS_A)
        self.assertEqual(len(levels(found, 'ERROR')), 1)
        self.assertIn('b started before node:a', levels(found, 'ERROR')[0])

    def test_container_death_removes_components(self):
        log = (LOG_START.format('exe', 1) + '[exe-1] [INFO] [1.0] [box]: up\n' +
               "[INFO] [x]: Loaded node '/a' in container '/box'\n"
               '[ERROR] [exe-1]: process has died [pid 1]\n' +
               LOG_START.format('b', 2))
        self.assertEqual(len(levels(lo.check_log(log, NEEDS_A), 'ERROR')), 1)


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


class ActivationTests(unittest.TestCase):
    DEPS = {'b': {'activate_needs': ['state:a=active']}}

    def found(self, names, autostart=True):
        manager = ('Node(executable="lifecycle_manager", parameters=[{'
                   f'"autostart": {autostart}, "node_names": {names}}}])')
        return launch(f'{node("a")}, {node("b")}, {manager}', self.DEPS)

    def test_manager_order(self):
        self.assertEqual(self.found(['a', 'b']), [])
        errors = levels(self.found(['b', 'a']), 'ERROR')
        self.assertIn('activates b before a', errors[0])

    def test_provider_outside_the_manager_is_a_warning(self):
        self.assertEqual([f.level for f in self.found(['b'])], ['WARN'])

    def test_log(self):
        say = '[m-1] [INFO] [1.0] [lifecycle_manager_x]: {}\n'
        up = {n: say.format(f'Activating {n}')
                 + say.format(f'Server {n} connected with bond.') for n in 'ab'}
        head = LOG_START.format('m', 1)
        good = lo.check_log(head + up['a'] + up['b'], self.DEPS)
        self.assertEqual(levels(good, 'ERROR'), [])
        errors = levels(lo.check_log(head + up['b'] + up['a'], self.DEPS), 'ERROR')
        self.assertIn('b was activated before state:a=active', errors[0])


class LiveLogTests(unittest.TestCase):
    """A trimmed log from a real Humble composed launch."""

    def check(self, deps):
        with open(sample('composed_live.log')) as f:
            return levels(lo.check_log(f.read(), deps), 'ERROR')

    def test_real_order(self):
        manager = {'needs': ['node:map_saver'],
                   'activate_needs': ['node:map_saver']}
        self.assertEqual(self.check({'map_saver': {},
                                     'lifecycle_manager_test': manager}), [])

    def test_real_violations(self):
        errors = self.check({
            'map_saver': {'needs': ['node:lifecycle_manager_test'],
                          'activate_needs': ['state:map_saver=active']},
            'lifecycle_manager_test': {}})
        self.assertEqual(len(errors), 2, errors)
        self.assertIn('was activated before', errors[1])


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
