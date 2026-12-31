import pytest
from fake import FakeBridge
from grasp_hexapod_bt import hexapod_bt as bt
from grasp_hexapod_bt.bt_monitor import render_full


RECOVERY = ["home", "spin_search", "approach", "climb", "home", "dock", "home"]
RELEASE = ["home", "release", "home"]


def advance(tree, until):
    ctx = tree.context
    while ctx.t < until:
        ctx.t += .5
        if bt.tick(tree, .5) != bt.Status.RUNNING:
            break


@pytest.mark.parametrize("script,modes,events", [
    ({"mission": "release"}, RELEASE, ["RELEASED", "RESET_DONE", "DONE"]),
    ({}, RECOVERY, ["LANDED", "CLAMPED", "RESET_DONE", "DONE"]),
    ({"sensor_bad_windows": {"encoder": [(29., 31.)]}, "cov_bad_windows": [(15., 18.)]},
     RECOVERY, ["LANDED", "CLAMPED", "RESET_DONE", "DONE"]),
    ({"mode_fail": {"dock": {"at": 40.}}}, RECOVERY[:-1], ["LANDED", "FAILED"]),
    ({"mission": "release", "mode_fail": {"release": {}}}, RELEASE[:-1], ["FAILED"]),
    ({"mode_never": ["climb"], "mode_timeouts": {"climb": 5.}},
     RECOVERY[:4], ["LANDED", "FAILED"]),
    ({"sensor_bad": "imu"}, [], ["FAILED"]),
    ({"cov_always_bad": True}, ["home"], ["LANDED", "FAILED"]),
    ({"sensor_offline": "gps"}, [], ["FAILED"]),
    ({"task_cmd_value": "bad"}, [], ["FAILED"]),
    ({"pause_windows": [(10., 60.)], "abort_at": 12.}, RECOVERY[:2], ["LANDED", "FAILED"]),
    ({"remote_reset_at": 65.}, RECOVERY[:-1], ["LANDED", "CLAMPED", "FAILED"]),
    ({"deploy": 999.}, ["home"], ["FAILED"]),
    ({"landing": 999.}, ["home"], ["FAILED"]),
])
def test_mission(script, modes, events):
    ctx = FakeBridge(script)
    tree = bt.build_hexapod_tree(ctx)
    advance(tree, 200.)
    assert tree.status == bt.Status.SUCCESS  # Failure reporting itself succeeds.
    assert ctx.status_log == events
    assert [mode for _, mode in ctx.switch_log] == modes
    assert ctx.receive_task_command() is None
    snap = bt.snapshot_tree(tree, events[-1])
    assert snap["mission_status"] == events[-1]
    assert snap["nodes"][0]["depth"] == 0
    assert "任务结果=" + events[-1] in render_full(snap)


@pytest.mark.parametrize("mode", bt.REMOTE_MODES)
def test_remote(mode):
    ctx = FakeBridge({"remote_target": mode})
    tree = bt.build_remote_test_tree(ctx)
    advance(tree, 80.)
    if mode == "walk":
        assert tree.status == bt.Status.RUNNING
        ctx.remote_target = "idle"
        advance(tree, 81.)
    assert tree.status == bt.Status.SUCCESS
    assert [m for _, m in ctx.switch_log] == [mode]


def test_paused_watchdogs_and_snapshot():
    ctx = FakeBridge({"pause_windows": [(3., 150.), (160., 320.)],
                      "deploy": 151., "mode_approach": 325., "mode_timeouts": {"approach": 15.}})
    tree = bt.build_hexapod_tree(ctx, deploy_timeout_s=5.)
    advance(tree, 100.)
    assert bt.snapshot_tree(tree)["active_phase"] == "任务暂停监护_可恢复"
    advance(tree, 260.)
    assert [m for _, m in ctx.switch_log] == RECOVERY[:3]
    assert "暂停" in bt.snapshot_tree(tree)["active_feedback"]
    advance(tree, 350.)
    assert ctx.status_log == ["LANDED", "CLAMPED", "RESET_DONE", "DONE"]


def test_guard_snapshots_clear_after_recovery():
    ctx = FakeBridge({"sensor_bad_windows": {"encoder": [(29., 31.)]},
                      "cov_bad_windows": [(15., 18.)], "pause_windows": [(34., 35.)]})
    tree = bt.build_hexapod_tree(ctx)
    for start, end, blocker, restored in ((15., 18., "WaitRtkPrecise", "接近导航"),
                                           (29., 31., "IsSensorDataOk", "攀爬"),
                                           (34., 35., "任务暂停监护_可恢复", "攀爬")):
        advance(tree, start)
        paused = bt.snapshot_tree(tree)
        assert paused["active_phase"] == blocker
        assert paused["active_feedback"]
        advance(tree, end + .5)
        recovered = bt.snapshot_tree(tree)
        assert restored in recovered["active_phase"]
        assert "执行中" in recovered["active_feedback"]
        assert not any(node["feedback"] == paused["active_feedback"] for node in recovered["nodes"])
