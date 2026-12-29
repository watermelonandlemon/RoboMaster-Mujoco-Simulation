# -*- coding: utf-8 -*-
"""Regression tests for active-input isolation between simulator episodes."""
import json
import ast
from pathlib import Path
import socket
import sys
import time


PROJECT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_DIR))

from control_input import (  # noqa: E402
    ControlInputReceiver,
    ZERO_FORCE,
    encode_force_packet,
)


def _free_ports(count):
    ports = []
    while len(ports) < count:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.bind(("127.0.0.1", 0))
            candidate = probe.getsockname()[1]
        finally:
            probe.close()
        if candidate not in ports:
            ports.append(candidate)
    return ports


def _origin(frame_id):
    return dict(sensor_session="f"*32, sensor_generation=8, episode_seq=frame_id-99,
                episode_frame=0, frame_id=frame_id, time_s=0.0334)


def _packet(force, sequence, frame_id=None):
    raw = encode_force_packet("active", force, sequence, "episode-test")
    packet = json.loads(raw.decode("utf-8"))
    if frame_id is not None:
        packet.update(version=2, **_origin(frame_id))
    return json.dumps(packet, separators=(",", ":")).encode("utf-8")


def _send(sender, port, force, sequence, frame_id=None):
    sender.sendto(_packet(force, sequence, frame_id), ("127.0.0.1", port))


def _wait_for_frame(receiver, frame_id, timeout=1.0):
    return receiver.wait_for_active_frame(frame_id, timeout=timeout)


def test_begin_episode_clears_cached_command_and_rejects_old_or_untagged_packets():
    active_port, passive_port = _free_ports(2)
    receiver = ControlInputReceiver(active_port=active_port, passive_port=passive_port)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    old_force = (1.0, -2.0, 3.0, 0.1, -0.2, 0.3)
    current_force = (-4.0, 5.0, -6.0, -0.4, 0.5, -0.6)

    try:
        receiver.expect_frame(_origin(100))
        _send(sender, active_port, old_force, sequence=1, frame_id=100)
        assert _wait_for_frame(receiver, 100)
        assert receiver.poll_inputs()[0] == old_force

        receiver.begin_episode(101)
        receiver.expect_frame(_origin(101))
        assert receiver.active_frame_id() == -1
        assert receiver.poll_inputs()[0] == ZERO_FORCE

        # A delayed packet from the old episode and an untagged packet must
        # not satisfy the new episode's first-frame handshake or set its force.
        _send(sender, active_port, old_force, sequence=2, frame_id=100)
        _send(sender, active_port, old_force, sequence=3)
        assert not _wait_for_frame(receiver, 101, timeout=0.05)
        assert receiver.active_frame_id() == -1
        assert receiver.poll_inputs()[0] == ZERO_FORCE

        _send(sender, active_port, current_force, sequence=4, frame_id=101)
        assert _wait_for_frame(receiver, 101)
        assert receiver.poll_inputs()[0] == current_force

        # A later-arriving packet from an earlier frame cannot overwrite the
        # valid current-episode command.
        _send(sender, active_port, old_force, sequence=5, frame_id=100)
        time.sleep(0.03)
        assert receiver.active_frame_id() == 101
        assert receiver.poll_inputs()[0] == current_force

        receiver.begin_episode(102)
        receiver.expect_frame(_origin(102))
        assert receiver.poll_inputs()[0] == ZERO_FORCE
        _send(sender, active_port, old_force, sequence=6, frame_id=101)
        assert not _wait_for_frame(receiver, 102, timeout=0.05)
        assert receiver.poll_inputs()[0] == ZERO_FORCE

        _send(sender, active_port, current_force, sequence=7, frame_id=102)
        assert _wait_for_frame(receiver, 102)
        assert receiver.poll_inputs()[0] == current_force
    finally:
        sender.close()
        receiver.close()


def test_headless_starts_input_barrier_before_episode_reset():
    source = (PROJECT_DIR / "headless.py").read_text(encoding="utf-8")
    module = ast.parse(source)
    simulator = next(
        node for node in module.body
        if isinstance(node, ast.ClassDef) and node.name == "HeadlessBatchSimulator"
    )
    run_episode = next(
        node for node in simulator.body
        if isinstance(node, ast.FunctionDef) and node.name == "_run_episode"
    )
    calls = []
    for node in ast.walk(run_episode):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
            continue
        owner = node.func.value
        if isinstance(owner, ast.Name) and owner.id == "self":
            calls.append(("self", node.func.attr, node.lineno))
        elif isinstance(owner, ast.Attribute) and isinstance(owner.value, ast.Name) and owner.value.id == "self":
            calls.append((owner.attr, node.func.attr, node.lineno))
    barrier_line = next(line for owner, method, line in calls
                        if owner == "control_input" and method == "begin_episode")
    reset_line = next(line for owner, method, line in calls if owner == "self" and method == "_reset_episode")

    assert barrier_line < reset_line
