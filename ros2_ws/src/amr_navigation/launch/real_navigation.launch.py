"""[초안-팀합의필요] Stock Jazzy navigation with a docking-server option.

ros2 launch amr_navigation real_navigation.launch.py docking:=remap|exclude \
    params_file:=<private nav2_real.yaml> use_sim_time:=False

Not a robot bringup. Verify the graph with amr_navigation.velocity_graph.
"""
from amr_navigation.launch_variants import variant_launch_description


def generate_launch_description():
    return variant_launch_description()
