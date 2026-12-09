"""Check the environment before starting the shared airport SIM tools."""
import os


def require_airport_sim():
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isascii() or not domain.isdecimal() or int(domain) in (0, 3):
        raise ValueError("Choose a dedicated SIM ROS domain (0 is the default, 3 is the classroom robot)")
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise ValueError("Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST for the airport SIM")
    if not os.environ.get("GZ_PARTITION", "").strip():
        raise ValueError("Set a dedicated GZ_PARTITION for the airport SIM")
