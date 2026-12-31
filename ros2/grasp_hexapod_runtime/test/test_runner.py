import signal
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.node import Node

from grasp_hexapod_runtime import runner


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_runner_real_signal_finishes_callback(sig):
    saved = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    events = []

    class Probe(Node):
        def __init__(self):
            super().__init__("runner_probe", namespace="/hexapod_sim/runtime")
            self.create_timer(.01, self.fire)

        def fire(self):
            assert not events and callable(signal.getsignal(sig))
            events.append("inside")
            signal.raise_signal(sig)
            assert self.context.ok()
            events.append("returned")

        def destroy_node(self):
            assert self.context.ok()
            events.append("destroy")
            super().destroy_node()

    def before(node):
        assert node.context.ok()
        events.append("before")

    runner.run_node(Probe, before_destroy=before)
    assert events == ["inside", "returned", "before", "destroy"]
    assert not rclpy.ok()
    assert all(signal.getsignal(s) == handler for s, handler in saved.items())


@pytest.mark.parametrize("failure", ["init", "resource", "before"])
def test_runner_restores_resources_on_failure(monkeypatch, failure):
    events = []
    saved = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}

    def init(**_kwargs):
        events.append("init")
        if failure == "init":
            raise ValueError("init")

    def before(_node):
        events.append("before")
        if failure == "before":
            raise ValueError("before")

    fake = SimpleNamespace(init=init, try_shutdown=lambda: events.append("shutdown"))
    monkeypatch.setattr(runner, "rclpy", fake)
    node = SimpleNamespace(destroy_node=lambda: events.append("destroy"))
    with pytest.raises(ValueError, match=failure):
        with runner.node_session(lambda: node, before) as (current, _spin):
            assert current is node
            if failure == "resource":
                raise ValueError("resource")
    assert events == (["init"] if failure == "init" else ["init", "before", "destroy", "shutdown"])
    assert all(signal.getsignal(s) == handler for s, handler in saved.items())


@pytest.mark.parametrize("failure", [None, "spin", "remove"])
def test_runner_registers_once_and_releases_before_node(monkeypatch, failure):
    events = []
    node = SimpleNamespace(context=object(), destroy_node=lambda: events.append("destroy"))

    class Executor:
        def __init__(self, *, context):
            assert context is node.context
            events.append("executor")

        def add_node(self, current):
            assert current is node
            events.append("add")
            return True

        def spin_once(self, *, timeout_sec):
            assert timeout_sec == .05
            events.append("spin")
            if events.count("spin") == 3 and failure == "spin":
                raise RuntimeError("spin")

        def remove_node(self, current):
            assert current is node
            events.append("remove")
            if failure == "remove":
                raise RuntimeError("remove")

        def shutdown(self):
            events.append("stop executor")

    monkeypatch.setattr(runner, "SingleThreadedExecutor", Executor)
    monkeypatch.setattr(runner, "rclpy", SimpleNamespace(
        init=lambda **kw: events.append("init"), ok=lambda: events.count("spin") < 3,
        try_shutdown=lambda: events.append("shutdown")))

    def run():
        runner.run_node(lambda: node, before_destroy=lambda _: events.append("before"))

    if failure:
        with pytest.raises(RuntimeError, match=failure):
            run()
    else:
        run()
    assert events == ["init", "executor", "add", "spin", "spin", "spin",
                      "remove", "stop executor", "before", "destroy", "shutdown"]
