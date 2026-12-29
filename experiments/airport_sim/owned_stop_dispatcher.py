"""Airport SIM dispatcher with sender-side motion goal ownership and Gazebo stop evidence."""
import fcntl
import json
from functools import partial
import os
from pathlib import Path
import time
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from amr_navigation.gate1_mock import Nav2Dispatcher, NavigationObservation, UNCONFIRMED_STOP
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_action_status_default
from rclpy.time import Time
from unique_identifier_msgs.msg import UUID

from motion_ownership import reserved_motion, split_motion_key
from report_runs import planar_pose
from stop_evidence import StopEvidence


WORLD_ODOM = "/airport/world_odom"
CANCEL_RETRY_S = 1.0


class OwnedStopDispatcher(Nav2Dispatcher):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.directory = Path(os.environ["MOVEIT_SIM_LEDGER"])
        self.states = {}
        self.proofs = {}
        self._last_hold = {}
        self.consumed = set()
        self.cancels = {}
        self.pending_seals = set()
        self.cancel_clients = {
            action: self.node.create_client(CancelGoal, f"/{action}/_action/cancel_goal")
            for action in ("follow_path", "spin", "backup")
        }
        # Airport Jazzy profile: these four behavior actions can also move the base.
        actions = ("follow_path", "spin", "backup", "drive_on_heading", "assisted_teleop")
        self.motion_status = [
            self.node.create_subscription(
                GoalStatusArray, f"/{action}/_action/status", partial(self._status, action),
                qos_profile_action_status_default)
            for action in actions
        ]
        self.node.create_subscription(Odometry, WORLD_ODOM, self._position, 500)
        self.node.create_timer(.05, self._cancel_children, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def behavior_tree_for(self, ticket):
        pending = {gid for gid, rec in self.records.items()
                   if rec.terminal in UNCONFIRMED_STOP and gid not in self.consumed}
        directory = self.directory / ticket.nav_goal_id
        tree = ET.parse(self.directory / "base.xml")
        follows = list(tree.iter("FollowPath"))
        if len(follows) != 1:
            raise ValueError("Owned stop requires a single FollowPath node")
        follows[0].tag = "MoveitOwnedFollow"
        follows[0].set("parent_uuid", ticket.nav_goal_id)
        for tag in ("Spin", "BackUp", "AirportGuardedBackUp"):
            for behavior in tree.iter(tag):
                behavior.tag = "MoveitOwned" + tag
                behavior.set("parent_uuid", ticket.nav_goal_id)
        directory.mkdir()
        (directory / "lock").touch(exist_ok=False)
        destination = directory / "tree.xml"
        tree.write(destination, encoding="utf-8")
        if pending:
            checked_sim = self.node.get_clock().now().nanoseconds
            checked_steady = time.monotonic()
            evidence = {}
            for gid in sorted(pending):
                proof = self.proofs.get(gid)
                if not proof or not proof.confirmed(checked_sim, checked_steady):
                    raise ValueError("Missing fresh evidence for replacement")
                evidence[gid] = {
                    "children": {child: proof.states[child] for child in sorted(proof.children)},
                    "not_before_sim_ns": proof.not_before_ns,
                    "last_received": proof.received, "positions": list(proof.samples),
                }
            with (directory / "release.json").open("x") as stream:
                json.dump(dict(replacement=ticket.nav_goal_id, checked_sim_ns=checked_sim,
                               checked_steady=checked_steady, parents=evidence), stream)
        # Serializing evidence must not extend its validity.
        if not all(self.confirmed_stop(gid) for gid in pending):
            raise ValueError("Controller stop evidence expired before dispatch")
        self.consumed.update(pending)
        return str(destination)

    def _seal(self, gid):
        if gid in self.proofs:
            return
        directory = self.directory / gid
        try:
            with (directory / "lock").open() as lock:
                # Prevent the next sender immediately. A sender already inside
                # the critical section must finish before its UUIDs can be read.
                (directory / "closed").touch()
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    self.pending_seals.add(gid)
                    return
                children = reserved_motion(directory)
        except OSError as error:
            # Retry on the existing timer so a transient read failure cannot
            # strand a late child. No child can be targeted until the seal succeeds.
            if gid not in self.pending_seals:
                self.log.error(f"Could not seal SIM FollowPath goals for {gid}: {error}")
            self.pending_seals.add(gid)
            return
        self.pending_seals.discard(gid)
        self.proofs[gid] = StopEvidence(children)
        self.proofs[gid].status(self.states)

    def cancel(self, gid):
        record = self.records.get(gid)
        if record and record.state == "ACTIVE":
            self._seal(gid)
        return super().cancel(gid)

    def _terminal(self, gid, terminal, detail, err=0):
        if terminal in UNCONFIRMED_STOP:
            self._seal(gid)
        super()._terminal(gid, terminal, detail, err)

    def _status(self, action, message):
        # Scope UUIDs by action so cancellation always goes to the original server.
        prefix = "" if action == "follow_path" else action + "."
        updates = {prefix + bytes(s.goal_info.goal_id.uuid).hex(): s.status
                   for s in message.status_list}
        self.states.update(updates)
        for gid, proof in self.proofs.items():
            if gid not in self.consumed:
                proof.status(updates)

    def _position(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        pose = planar_pose(message.pose.pose)
        for gid, proof in self.proofs.items():
            if gid not in self.consumed and self.records[gid].terminal in UNCONFIRMED_STOP:
                if (message.header.frame_id == "world" and message.child_frame_id == "base_footprint"
                        and self._motion_status_ready() and self._world_observer_ready()):
                    proof.position(stamp, pose, time.monotonic(), self.node.get_clock().now().nanoseconds)
                else:
                    proof.reset_window()

    def _cancel_children(self):
        for gid in tuple(self.pending_seals):
            self._seal(gid)
        targets = {child for gid, proof in self.proofs.items() if gid not in self.consumed
                   for child in proof.cancel_targets()}
        now = time.monotonic()
        for child, (deadline, future) in list(self.cancels.items()):
            if child in targets and now < deadline:
                continue
            if future is not None and not future.done():
                action, _ = split_motion_key(child)
                self.cancel_clients[action].remove_pending_request(future)
            del self.cancels[child]
        # Only the action status can retire a stop request. If the child is
        # still ACCEPTED/EXECUTING, retry the same UUID at most once per second.
        for child in targets - self.cancels.keys():
            action, uuid = split_motion_key(child)
            client = self.cancel_clients[action]
            if not client.service_is_ready():
                continue
            request = CancelGoal.Request()
            request.goal_info.goal_id = UUID(uuid=list(bytes.fromhex(uuid)))
            try:
                future = client.call_async(request)
            except RuntimeError as error:
                self.log.warn(f"SIM controller cancel pending for {child}: {error}")
                future = None
            self.cancels[child] = (now + CANCEL_RETRY_S, future)

    def inspect(self, gid):
        if gid in self.consumed:
            # The replacement has already used this observation. Its predecessor
            # must neither block subsequent goals nor authorize another restart.
            return NavigationObservation.UNKNOWN, False, "stop evidence already consumed"
        return super().inspect(gid)

    def _world_observer_ready(self):
        writers = self.node.get_publishers_info_by_topic(WORLD_ODOM)
        return (len(writers) == 1 and writers[0].node_namespace == "/" and
                writers[0].node_name == "airport_pose_observer")

    def _motion_status_ready(self):
        return all(sub.get_publisher_count() == 1 for sub in self.motion_status)

    def confirmed_stop(self, gid):
        if gid in self.consumed:
            return True
        proof = self.proofs.get(gid)
        if not proof or self.records[gid].terminal not in UNCONFIRMED_STOP:
            return False
        if not self._motion_status_ready() or not self._world_observer_ready():
            # A lookup can observe a writer gap between odometry callbacks.
            proof.reset_window()
            return False
        now = self.node.get_clock().now().nanoseconds
        reason = proof.hold_reason(now, time.monotonic())
        if reason is None:
            self._last_hold.pop(gid, None)
            return True
        if self._last_hold.get(gid) != reason:
            self._last_hold[gid] = reason
            age = now - proof.samples[-1][0] if proof.samples else None
            self.log.warn(f"SIM stop hold {gid} reason={reason} "
                          f"samples={len(proof.samples)} pose_age_ns={age}")
        return False
