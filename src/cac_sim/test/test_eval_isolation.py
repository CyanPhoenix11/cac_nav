"""Evaluation-only ground truth stays out of the autonomy graph.

Rulebook Autonomy 2/6: no start pose, orientation or obstacle locations may be given to
the robot. The simulator knows them (it generated the world); these checks keep that
knowledge in the evaluation/visual nodes only:
  - the obstacle ground-truth publisher is launched only with eval:=true;
  - no autonomy module reads a ground-truth topic, Gazebo poses or the seeded layout.
"""
import ast
import os
import re

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
PKG = os.path.join(ROOT, 'cac_sim')
# nodes that may know the truth: they never publish anything the autonomy stack consumes
EVAL_ONLY = {'obstacle_spawner.py', 'material_visualizer.py', 'arena_layout.py', '__init__.py'}
FORBIDDEN = ('ground_truth', '/world/', 'pose/info', 'dynamic_pose', 'generate_layout', 'random_seed')


def _autonomy_modules():
    return sorted(f for f in os.listdir(PKG) if f.endswith('.py') and f not in EVAL_ONLY)


def test_autonomy_modules_never_touch_ground_truth():
    assert 'mission_state_machine.py' in _autonomy_modules()
    hits = []
    for f in _autonomy_modules():
        src = open(os.path.join(PKG, f)).read()
        code = ast.unparse(ast.parse(src))        # comments/docstring prose cannot trigger it falsely
        for word in FORBIDDEN:
            for node in ast.walk(ast.parse(code)):
                if isinstance(node, ast.Constant) and isinstance(node.value, str) and word in node.value:
                    hits.append((f, word, node.value[:60]))
                name = getattr(node, 'attr', None) or getattr(node, 'id', '')
                if isinstance(node, (ast.Attribute, ast.Name)) and word in name:
                    hits.append((f, word))
    assert not hits, hits


def test_ground_truth_node_only_launched_for_evaluation():
    src = open(os.path.join(ROOT, 'launch', 'cac_sim.launch.py')).read()
    m = re.search(r"ground_truth = Node\((.*?)\n    \)", src, re.S)
    assert m and "executable='obstacle_spawner'" in m.group(1)
    assert 'condition=IfCondition(str(evaluation))' in m.group(1)
    assert "evaluation = _bool(context, 'eval')" in src
    assert re.search(r"DeclareLaunchArgument\('eval', default_value='false'", src)


def test_mission_node_gets_no_seed_or_spawn_pose():
    src = open(os.path.join(ROOT, 'launch', 'cac_sim.launch.py')).read()
    m = re.search(r"mission_state_machine = Node\((.*?)\n    \)", src, re.S)
    assert m and 'seed' not in m.group(1) and 'robot_x' not in m.group(1) and 'layout' not in m.group(1)
