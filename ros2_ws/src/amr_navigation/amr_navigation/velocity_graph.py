"""Check the live Nav2 velocity graph for one docking option. [초안-팀합의필요]

python3 -m amr_navigation.velocity_graph --expect remap|exclude|stock [--wait 8]

Reads graph endpoints only: no publisher, subscriber or goal is created. A graph
owner list does not prove which node sent a given message.

Expected for remap and exclude (stock only reports the bypass):
- /cmd_vel_nav: controller_server x1, behavior_server >=1, docking_server x1 only
  for remap; sole subscriber velocity_smoother
- /cmd_vel_smoothed: sole publisher velocity_smoother; subscriber collision_monitor
- /cmd_vel: sole publisher collision_monitor
- every endpoint on the three topics is TwistStamped
"""
import json
import sys

STAMPED = 'geometry_msgs/msg/TwistStamped'
TOPICS = ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel')
EXPECT = ('remap', 'exclude', 'stock')


def evaluate(graph, nodes, expect):
    """graph: {topic: {'pubs': [(node, type)], 'subs': [(node, type)]}}; nodes: names."""
    if expect not in EXPECT:
        raise ValueError(expect)
    problems, notes = [], []
    get = lambda t, k: graph.get(t, {}).get(k, [])
    for topic in TOPICS:
        for kind in ('pubs', 'subs'):
            for owner, kind_type in get(topic, kind):
                if kind_type != STAMPED:
                    problems.append(f'{topic} {kind} {owner}: {kind_type}')
    names = lambda t, k: sorted(o for o, _ in get(t, k))
    nav = names('/cmd_vel_nav', 'pubs')
    final = names('/cmd_vel', 'pubs')
    dock_node = 'docking_server' in nodes
    dock_out = [t for t in TOPICS if 'docking_server' in names(t, 'pubs')]
    summary = dict(cmd_vel_nav=nav, cmd_vel_smoothed=names('/cmd_vel_smoothed', 'pubs'),
                   cmd_vel=final, docking_node=dock_node, docking_publishes=dock_out,
                   cmd_vel_subscribers=names('/cmd_vel', 'subs'))
    if 'docking_server' in final:
        notes.append('docking_server publishes /cmd_vel directly: smoother and collision monitor skipped')
    if expect == 'stock':
        if 'docking_server' not in final:
            problems.append('stock layout expected docking_server on /cmd_vel')
        return dict(expect=expect, ok=not problems, problems=problems, notes=notes, **summary)
    if nav.count('controller_server') != 1:
        problems.append(f'/cmd_vel_nav controller_server count {nav.count("controller_server")}')
    if nav.count('behavior_server') < 1:
        problems.append('/cmd_vel_nav has no behavior_server publisher')
    allowed = {'controller_server', 'behavior_server'} | ({'docking_server'} if expect == 'remap' else set())
    extra = sorted(set(nav) - allowed)
    if extra:
        problems.append(f'/cmd_vel_nav unexpected publishers {extra}')
    if names('/cmd_vel_nav', 'subs') != ['velocity_smoother']:
        problems.append(f'/cmd_vel_nav subscribers {names("/cmd_vel_nav", "subs")}')
    if names('/cmd_vel_smoothed', 'pubs') != ['velocity_smoother']:
        problems.append(f'/cmd_vel_smoothed publishers {names("/cmd_vel_smoothed", "pubs")}')
    if 'collision_monitor' not in names('/cmd_vel_smoothed', 'subs'):
        problems.append('/cmd_vel_smoothed not read by collision_monitor')
    if final != ['collision_monitor']:
        problems.append(f'/cmd_vel publishers {final}')
    if expect == 'remap':
        if not dock_node or nav.count('docking_server') != 1 or dock_out != ['/cmd_vel_nav']:
            problems.append('remap: docking_server must exist and publish only /cmd_vel_nav once')
    elif dock_node or dock_out:
        problems.append('exclude: docking_server node or publisher still present')
    if names('/cmd_vel', 'subs'):
        notes.append('/cmd_vel has subscribers: not an isolated offline graph')
    return dict(expect=expect, ok=not problems, problems=problems, notes=notes, **summary)


def read_graph(node):
    graph = {}
    for topic in TOPICS:
        graph[topic] = dict(
            pubs=[(p.node_name, p.topic_type) for p in node.get_publishers_info_by_topic(topic)],
            subs=[(s.node_name, s.topic_type) for s in node.get_subscriptions_info_by_topic(topic)])
    return graph, set(node.get_node_names())


def main(argv=None):
    import argparse
    import time
    import rclpy
    parser = argparse.ArgumentParser(description='Check the Nav2 velocity graph.')
    parser.add_argument('--expect', choices=EXPECT, required=True)
    parser.add_argument('--wait', type=float, default=8.0, help='discovery time in seconds')
    a = parser.parse_args(argv)
    rclpy.init()
    node = rclpy.create_node('amr_velocity_graph_check')
    try:
        end = time.monotonic() + a.wait
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        graph, nodes = read_graph(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = evaluate(graph, nodes, a.expect)
    print(json.dumps(result, ensure_ascii=False, indent=1))
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
