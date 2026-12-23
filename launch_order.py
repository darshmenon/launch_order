#!/usr/bin/env python3
"""Find ROS 2 nodes that start before the things they depend on."""
import argparse
import ast
import json
import os
import re
import sys
from dataclasses import dataclass, field

NODE_CALLS = ('Node', 'LifecycleNode', 'ComposableNodeContainer',
              'ComposableNode')
NO_EFFECT_ON_ORDER = ('DeclareLaunchArgument', 'SetEnvironmentVariable',
                      'SetLaunchConfiguration', 'SetParameter',
                      'PushRosNamespace', 'LogInfo')
NEED_KEYS = ('needs', 'activate_needs')
KINDS = ('node', 'topic', 'service', 'state')
STATES = ('inactive', 'active')


class InputError(Exception):
    pass


@dataclass
class Finding:
    level: str  # ERROR, WARN or NOTE
    message: str

    def __str__(self):
        return f'{self.level}: {self.message}'


# ---------------------------------------------------------------- dependencies

def load_deps(path):
    try:
        with open(path) as f:
            deps = json.load(f)['nodes']
    except (OSError, ValueError, KeyError, TypeError) as e:
        raise InputError(f'cannot read dependency file {path}: {e!r}')
    for name, info in deps.items():
        for need in [n for k in NEED_KEYS for n in info.get(k, [])]:
            kind, _, value = need.partition(':')
            bad_state = kind == 'state' and value.partition('=')[2] not in STATES
            if kind not in KINDS or not value or bad_state:
                raise InputError(f'{name}: bad need "{need}"')
    return deps


def providers_of(need, deps):
    """Names of the nodes that satisfy a need."""
    kind, _, value = need.partition(':')
    if kind == 'node':
        return [value]
    if kind == 'state':
        return [value.partition('=')[0]]
    return [n for n, i in deps.items() if value in i.get(kind + 's', [])]


# ---------------------------------------------------------------- launch files

@dataclass
class Node:
    name: str
    delay: float = 0.0                        # sum of TimerAction periods
    gates: set = field(default_factory=set)   # (node, 'start' | 'exit' | state)
    lifecycle: bool = False
    params: dict = field(default_factory=dict)


def call_name(node):
    if not isinstance(node, ast.Call):
        return None
    f = node.func
    return f.id if isinstance(f, ast.Name) else getattr(f, 'attr', None)


class LaunchReader:
    """Reads a launch file as syntax only; the file is never executed."""

    def __init__(self, source, path=None, packages=None):
        self.notes = []
        self.nodes = {}
        self.repeated = []
        self.packages = packages or {}
        self.vars = {}
        self.path = os.path.abspath(path) if path else None
        self.stack = [os.path.realpath(path)] if path else []
        self.prefix = ''
        self.read(source, 0.0, set())
        if self.repeated:
            self.notes.append('defined more than once, first definition used: '
                              + ', '.join(sorted(set(self.repeated))))

    def note(self, text):
        self.notes.append(self.prefix + text)

    def read(self, source, delay, gates):
        try:
            tree = ast.parse(source)
        except SyntaxError as e:
            raise InputError(f'{self.prefix}launch file does not parse: {e}')
        roots = []
        for n in ast.walk(tree):
            if isinstance(n, ast.Assign):
                for t in n.targets:
                    if isinstance(t, ast.Name):
                        self.vars[t.id] = n.value
        for n in ast.walk(tree):
            name = call_name(n)
            if name == 'LaunchDescription' and n.args:
                roots.append(n.args[0])
            elif name == 'add_action' and n.args:
                roots.append(n.args[0])
        if not roots:
            raise InputError(f'{self.prefix}no LaunchDescription actions found')
        for root in roots:
            self.visit(root, delay, gates)

    def resolve(self, expr):
        seen = set()
        while isinstance(expr, ast.Name) and expr.id in self.vars:
            if expr.id in seen:
                break
            seen.add(expr.id)
            expr = self.vars[expr.id]
        return expr

    def value(self, expr, default=None):
        """Literal value of an expression, following simple variables."""
        expr = self.resolve(expr)
        if isinstance(expr, (ast.List, ast.Tuple)):
            return [self.value(e) for e in expr.elts]
        if isinstance(expr, ast.Dict):
            return {self.value(k): self.value(v)
                    for k, v in zip(expr.keys, expr.values) if k is not None}
        if isinstance(expr, ast.Constant):
            return expr.value
        return default

    def node_name(self, expr):
        """Node name of a Node(...) call or a variable holding one."""
        expr = self.resolve(expr)
        if call_name(expr) not in NODE_CALLS:
            return None
        kw = {k.arg: k.value for k in expr.keywords}
        for key in ('name', 'executable'):
            if key in kw:
                value = self.value(kw[key])
                if isinstance(value, str):
                    return value
        return None

    def visit(self, expr, delay, gates):
        expr = self.resolve(expr)
        if isinstance(expr, (ast.List, ast.Tuple)):
            for item in expr.elts:
                self.visit(item, delay, gates)
            return
        name = call_name(expr)
        if name is None:
            self.note(f'line {expr.lineno}: action not understood, skipped')
            return
        kw = {k.arg: k.value for k in expr.keywords}
        if 'condition' in kw:
            self.note(
                f'line {expr.lineno}: condition ignored, action assumed to run')
        if name in NODE_CALLS:
            added = self.add_node(expr, kw, delay, gates)
            if name == 'ComposableNodeContainer' and added:
                self.add_components(kw.get('composable_node_descriptions'),
                                    added, delay, gates)
        elif name == 'LoadComposableNodes':
            self.add_components(kw.get('composable_node_descriptions'),
                                self.container_name(kw.get('target_container')),
                                delay, gates)
        elif name == 'IncludeLaunchDescription':
            self.include(expr, kw, delay, gates)
        elif name == 'TimerAction':
            period = self.value(kw.get('period', expr.args[0] if expr.args else None))
            if not isinstance(period, (int, float)):
                self.note(
                    f'line {expr.lineno}: timer period is not a number, taken as 0')
                period = 0.0
            actions = kw.get('actions', expr.args[1] if len(expr.args) > 1 else None)
            if actions is not None:
                self.visit(actions, delay + period, gates)
        elif name == 'GroupAction':
            actions = kw.get('actions', expr.args[0] if expr.args else None)
            if actions is not None:
                self.visit(actions, delay, gates)
        elif name == 'RegisterEventHandler':
            handler = kw.get('event_handler', expr.args[0] if expr.args else None)
            self.visit_handler(self.resolve(handler), delay, gates)
        elif name not in NO_EFFECT_ON_ORDER:
            self.note(f'line {expr.lineno}: {name} not followed')

    def visit_handler(self, handler, delay, gates):
        name = call_name(handler)
        forms = {
            'OnProcessStart': ('target_action', 'on_start'),
            'OnProcessExit': ('target_action', 'on_exit'),
            'OnStateTransition': ('target_lifecycle_node', 'entities'),
        }
        if name not in forms:
            self.note(f'event handler {name} not followed')
            return
        kw = {k.arg: k.value for k in handler.keywords}
        target_key, actions_key = forms[name]
        target = self.node_name(kw.get(target_key))
        if target is None or actions_key not in kw:
            self.note(
                f'line {handler.lineno}: {name} target not resolved, skipped')
            return
        if name == 'OnProcessStart':
            event = 'start'
        elif name == 'OnProcessExit':
            event = 'exit'
        else:
            event = self.value(kw.get('goal_state'), 'unknown')
        self.visit(kw[actions_key], delay, gates | {(target, event)})

    def add_node(self, expr, kw, delay, gates):
        name = self.node_name(expr)
        if name is None:
            self.note(f'line {expr.lineno}: node name is not a literal, skipped')
            return None
        if name in self.nodes:
            self.repeated.append(name)
            return name
        params = {}
        for item in self.value(kw.get('parameters'), []) or []:
            if isinstance(item, dict):
                params.update(item)
        self.nodes[name] = Node(name, delay, set(gates),
                                call_name(expr) == 'LifecycleNode', params)
        return name

    def container_name(self, expr):
        name = self.node_name(expr)
        if name is None:
            value = self.value(expr)
            if isinstance(value, str):
                name = value.rsplit('/', 1)[-1]
        return name

    def add_components(self, expr, container, delay, gates):
        """Components wait for their container and load one at a time."""
        expr = self.resolve(expr)
        if expr is None:
            return
        if not isinstance(expr, (ast.List, ast.Tuple)):
            self.note(f'line {expr.lineno}: composable node list not understood')
            return
        if container is not None:
            gates = gates | {(container, 'start')}
        previous = None
        for item in expr.elts:
            item = self.resolve(item)
            if call_name(item) != 'ComposableNode':
                self.note(f'line {item.lineno}: composable node not understood')
                continue
            kw = {k.arg: k.value for k in item.keywords}
            waits = gates | ({(previous, 'start')} if previous else set())
            previous = self.add_node(item, kw, delay, waits) or previous

    def include(self, expr, kw, delay, gates):
        source = kw.get('launch_description_source',
                        expr.args[0] if expr.args else None)
        source = self.resolve(source)
        if (call_name(source) or '').endswith('LaunchDescriptionSource'):
            source = source.args[0] if source.args else next(
                (k.value for k in source.keywords), None)
        path = self.path_of(source)
        if path is None:
            reason = 'its path cannot be worked out'
        elif not path.endswith('.py'):
            reason = f'{path} is not a Python launch file'
        elif os.path.realpath(path) in self.stack:
            reason = f'{path} includes itself'
        elif not os.path.isfile(path):
            reason = f'{path} does not exist'
        else:
            saved = self.vars, self.path, self.prefix
            self.vars, self.path = {}, os.path.abspath(path)
            self.prefix = f'{os.path.basename(path)}: '
            self.stack.append(os.path.realpath(path))
            with open(path, errors='replace') as f:
                self.read(f.read(), delay, gates)
            self.stack.pop()
            self.vars, self.path, self.prefix = saved
            return
        self.note(f'line {expr.lineno}: include not followed, {reason}')

    def share_dir(self, package):
        if package in self.packages:
            return self.packages[package]
        for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
            share = os.path.join(prefix, 'share', package or '')
            if prefix and package and os.path.isdir(share):
                return share
        return None

    def path_of(self, expr, depth=0):
        """Evaluate the usual ways of writing a path, without running code."""
        expr = self.resolve(expr)
        if depth > 20 or expr is None:
            return None
        def get(e):
            return self.path_of(e, depth + 1)
        def join(items, how):
            parts = [get(i) for i in items]
            return None if not parts or None in parts else how(parts)
        if isinstance(expr, ast.Constant):
            return expr.value if isinstance(expr.value, str) else None
        if isinstance(expr, ast.Name):
            return self.path if expr.id == '__file__' else None
        if isinstance(expr, (ast.List, ast.Tuple)):
            return join(expr.elts, ''.join)
        name = call_name(expr)
        if name in ('get_package_share_directory', 'FindPackageShare'):
            arg = expr.args[0] if expr.args else next(
                (k.value for k in expr.keywords), None)
            return self.share_dir(self.value(arg))
        if name == 'join':
            return join(expr.args, lambda p: os.path.join(*p))
        if name == 'PathJoinSubstitution' and expr.args:
            items = self.resolve(expr.args[0])
            if isinstance(items, (ast.List, ast.Tuple)):
                return join(items.elts, lambda p: os.path.join(*p))
        if name in ('dirname', 'realpath', 'abspath') and expr.args:
            path = get(expr.args[0])
            return None if path is None else getattr(os.path, name)(path)
        return None


def ancestors(name, nodes):
    """Every node that the start of `name` waits for."""
    seen, todo = set(), [name]
    while todo:
        node = nodes.get(todo.pop())
        for target, _ in (node.gates if node else ()):
            if target not in seen:
                seen.add(target)
                todo.append(target)
    return seen


def check_launch(source, deps, path=None, packages=None):
    reader = LaunchReader(source, path, packages)
    nodes = reader.nodes
    managed, order = {}, {}
    for node in nodes.values():
        names = node.params.get('node_names')
        if isinstance(names, list):
            for index, n in enumerate(names):
                managed[n] = (node.name, node.params.get('autostart', False))
                order[n] = (node.name, index)

    findings = []
    for consumer, info in deps.items():
        if consumer not in nodes:
            continue
        c = nodes[consumer]
        before = ancestors(consumer, nodes)
        for key in NEED_KEYS:
            for need in info.get(key, []):
                names = providers_of(need, deps)
                present = [nodes[n] for n in names if n in nodes]
                if not present:
                    who = ', '.join(names) or 'no node in the dependency file provides it'
                    findings.append(Finding(
                        'ERROR', f'{consumer} needs {need}, but its provider is '
                                 f'not launched ({who})'))
                    continue
                if key == 'needs':
                    results = [judge(c, p, need, before, nodes, managed)
                               for p in present]
                    what = 'needs'
                else:
                    results = [judge_activation(c, p, need, before, nodes,
                                                managed, order) for p in present]
                    what = 'needs at activation'
                # With several providers, the best one decides.
                best = min(results,
                           key=lambda r: ('OK', 'WARN', 'ERROR').index(r[0]))
                if best[0] != 'OK':
                    findings.append(Finding(
                        best[0], f'{consumer} {what} {need}: {best[1]}'))
    findings += [Finding('NOTE', n) for n in reader.notes]
    return findings


def judge_activation(c, p, need, before, nodes, managed, order):
    """Like judge, for something needed only when c is activated."""
    if c.name not in order:
        return judge(c, p, need, before, nodes, managed)
    manager, index = order[c.name]
    if p.name in order and order[p.name][0] == manager:
        # A Nav2 manager configures every node, then activates them in order.
        if need == f'state:{p.name}=active' and order[p.name][1] >= index:
            return 'ERROR', (f'{manager} activates {c.name} before {p.name} '
                             '(see node_names)')
        return 'OK', ''
    level, reason = judge(c, p, need, before, nodes, managed)
    # Activation comes after process start, so start order alone proves nothing.
    return ('WARN' if level == 'ERROR' else level), reason


def judge(c, p, need, before, nodes, managed):
    """(level, reason) for consumer c depending on provider p."""
    if c.name in ancestors(p.name, nodes):
        return 'ERROR', f'{p.name} is only started after {c.name}'
    later = not c.gates and p.delay > c.delay
    if later:
        why = (f'{c.name} starts at {c.delay:g}s, before {p.name} '
               f'at {p.delay:g}s')
    if need.startswith('state:'):
        state = need.partition('=')[2]
        if (p.name, state) in c.gates:
            return 'OK', ''
        if not p.lifecycle and p.name not in managed:
            return 'ERROR', (f'{p.name} is not a LifecycleNode and no lifecycle '
                             f'manager lists it, so nothing makes it {state}')
        if later:
            return 'ERROR', why
        reason = f'nothing makes {c.name} wait until {p.name} is {state}'
        if p.name in managed and managed[p.name][1] is False:
            reason += f' ({managed[p.name][0]} has autostart off)'
        return 'WARN', reason
    if p.name in before:
        return 'OK', ''
    if later:
        return 'ERROR', why
    if not p.gates and c.delay > p.delay:
        return 'OK', ''
    return 'WARN', f'no start order between {p.name} and {c.name}'


# ---------------------------------------------------------------- launch logs

ANSI = re.compile(r'\x1b\[[0-9;]*m')
STARTED = re.compile(r'\[([^\[\]]+)-(\d+)\]: process started with pid')
ENDED = re.compile(r'\[([^\[\]]+-\d+)\]: process has (?:died|finished)')
OUTPUT = re.compile(
    r'\[([^\[\]]+-\d+)\] \[(?:DEBUG|INFO|WARN|ERROR|FATAL)\] '
    r'\[[\d.]+\] \[([^\]]+)\]: (.*)')


LOADED = re.compile(r"Loaded node '([^']+)' in container '([^']+)'")


def process_names(lines, deps, components):
    """Map process tags such as lifecycle_manager-3 to node names."""
    loggers, tags = {}, {}
    for line in lines:
        m = STARTED.search(line)
        if m:
            tags[f'{m[1]}-{m[2]}'] = m[1]
        m = OUTPUT.search(line)
        if m:
            loggers.setdefault(m[1], []).append(m[2].split('.')[0])
    by_process = {i['process']: n for n, i in deps.items() if 'process' in i}
    names = {}
    for tag, base in tags.items():
        if tag in by_process or base in by_process:
            names[tag] = by_process.get(tag, by_process.get(base))
            continue
        # A container also prints under the names of the components in it.
        known = [n for n in loggers.get(tag, [])
                 if n in deps and n not in components]
        names[tag] = base if base in deps else (known[0] if known else base)
    return names


def check_log(text, deps):
    lines = [ANSI.sub('', line) for line in text.splitlines()]
    loads = [LOADED.search(line) for line in lines]
    components = {m[1].rsplit('/', 1)[-1] for m in loads if m}
    names = process_names(lines, deps, components)
    if not names:
        raise InputError('no "process started" lines found in the log')

    running, reached, seen = set(), set(), set()
    checked, pending, findings = set(), [], []

    hosted, tag_loggers = {}, {}
    activated, late = set(), []

    def activate(name, number):
        if name not in activated:
            activated.add(name)
            for need in deps.get(name, {}).get('activate_needs', []):
                if not satisfied(need, deps, running - {name}, reached):
                    late.append((name, need, number))

    def start(name, number):
        running.add(name)
        seen.add(name)
        if name not in checked:
            checked.add(name)
            for need in deps.get(name, {}).get('needs', []):
                if not satisfied(need, deps, running - {name}, reached):
                    pending.append((name, need, number))

    for number, line in enumerate(lines, 1):
        m = STARTED.search(line)
        if m:
            start(names[f'{m[1]}-{m[2]}'], number)
            continue
        m = LOADED.search(line)
        if m:
            name, container = (x.rsplit('/', 1)[-1] for x in m.groups())
            hosted.setdefault(container, set()).add(name)
            start(name, number)
            continue
        m = ENDED.search(line)
        if m and m[1] in names:
            gone = {names[m[1]]}
            for container, inside in hosted.items():
                if container in gone or container in tag_loggers.get(m[1], ()):
                    gone |= inside
            running -= gone
            reached -= {(n, s) for n in gone for s in STATES}
            continue
        m = OUTPUT.search(line)
        if not m:
            continue
        logger, message = m[2], m[3].strip()
        tag_loggers.setdefault(m[1], set()).add(logger)
        if 'lifecycle_manager' in logger:
            activating = re.fullmatch(r'Activating (\S+)', message)
            if activating:
                activate(activating[1], number)
                reached.add((activating[1], 'inactive'))
            bonded = re.fullmatch(r'Server (\S+) connected with bond\.', message)
            if bonded:
                reached.add((bonded[1], 'active'))
        if message.startswith('Creating bond (') and 'to lifecycle manager' in message:
            name = message[len('Creating bond ('):].partition(')')[0]
            reached.update((name, s) for s in STATES)

    problems = ([(c, n, i, 'started') for c, n, i in pending]
                + [(c, n, i, 'was activated') for c, n, i in late])
    for consumer, need, number, happened in sorted(problems, key=lambda p: p[2]):
        names_needed = providers_of(need, deps)
        if not any(n in seen for n in names_needed):
            tail = 'its provider never started'
        elif need.startswith('state:'):
            name, _, state = need[len('state:'):].partition('=')
            tail = (f'{name} became {state} only later' if (name, state) in reached
                    else f'the log never shows {name} becoming {state}')
        else:
            tail = 'no provider was running yet'
        findings.append(Finding(
            'ERROR', f'line {number}: {consumer} {happened} before {need} ({tail})'))
    findings += [Finding('NOTE', f'{n} is in the dependency file but never started')
                 for n in deps if n not in seen]
    return findings


def satisfied(need, deps, running, reached):
    if need.startswith('state:'):
        name, _, state = need[len('state:'):].partition('=')
        return (name, state) in reached
    return any(n in running for n in providers_of(need, deps))


# ---------------------------------------------------------------- command line

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', help='launch file (.py) or saved launch log')
    parser.add_argument('-d', '--deps', required=True, help='dependency JSON file')
    parser.add_argument('--strict', action='store_true',
                        help='exit 1 on warnings too')
    parser.add_argument('-p', '--package', action='append', default=[],
                        metavar='NAME=DIR',
                        help='share folder of a package used by included files')
    args = parser.parse_args(argv)
    if any('=' not in p for p in args.package):
        parser.error('--package takes NAME=DIR')
    packages = dict(p.split('=', 1) for p in args.package)
    try:
        deps = load_deps(args.deps)
        with open(args.input, errors='replace') as f:
            text = f.read()
        if args.input.endswith('.py'):
            findings = check_launch(text, deps, args.input, packages)
        else:
            findings = check_log(text, deps)
    except (InputError, OSError) as e:
        print(f'launch_order: {e}', file=sys.stderr)
        return 2
    for finding in findings:
        print(finding)
    errors = sum(f.level == 'ERROR' for f in findings)
    warnings = sum(f.level == 'WARN' for f in findings)
    print(f'{errors} error(s), {warnings} warning(s)')
    return 1 if errors or (args.strict and warnings) else 0


if __name__ == '__main__':
    sys.exit(main())
