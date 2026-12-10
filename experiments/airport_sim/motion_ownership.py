"""Sender and audit share these keys for the airport tree's motion actions."""
import re


MOTION_KEY = r"(?:(?:spin|backup)\.)?[0-9a-f]{32}"


def split_motion_key(key):
    action, dot, uuid = key.partition(".")
    return (action, uuid) if dot else ("follow_path", key)


def reserved_motion(directory):
    return {p.name for p in directory.iterdir() if re.fullmatch(MOTION_KEY, p.name)}
