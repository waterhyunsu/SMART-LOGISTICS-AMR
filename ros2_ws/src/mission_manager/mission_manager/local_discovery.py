"""Shared pre-init checks for the A-side MOCK and airport SIM entry points."""
from ipaddress import ip_address
import os


def dedicated_local_domain():
    domain = os.getenv('ROS_DOMAIN_ID', '')
    if (not domain.isascii() or not domain.isdecimal()
            or not 1 <= int(domain) <= 232 or int(domain) == 3
            or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        return False
    # Jazzy may still contact explicitly configured peers with LOCALHOST discovery.
    for item in os.getenv('ROS_STATIC_PEERS', '').split(';'):
        peer = item.strip()
        if not peer or peer.lower() == 'localhost':
            continue
        try:
            if not ip_address(peer).is_loopback:
                return False
        except ValueError:
            return False
    return True
