"""Check the environment before starting the shared airport SIM tools."""
from ipaddress import ip_address
import os
from uuid import UUID


def require_airport_sim():
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isascii() or not domain.isdecimal() or int(domain) in (0, 3):
        raise ValueError("Choose a dedicated SIM ROS domain (0 is the default, 3 is the classroom robot)")
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise ValueError("Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST for the airport SIM")
    # Jazzy still discovers explicitly listed peers when automatic discovery is LOCALHOST.
    for peer in os.environ.get("ROS_STATIC_PEERS", "").split(";"):
        peer = peer.strip()
        if not peer or peer.lower() == "localhost":
            continue
        try:
            if ip_address(peer).is_loopback:
                continue
        except ValueError:
            pass
        raise ValueError("Unset ROS_STATIC_PEERS or use only loopback addresses for the airport SIM")
    if not os.environ.get("GZ_PARTITION", "").strip():
        raise ValueError("Set a dedicated GZ_PARTITION for the airport SIM")


def shutdown_service(trial_id):
    return f"/airport_trial_{UUID(trial_id).hex}/manage_navigation"
