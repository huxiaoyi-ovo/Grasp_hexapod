"""Offline checks for direct clocks and source-stamp matching. No ROS fixtures."""
from io import StringIO
import json
from pathlib import Path

import pytest

from profile_summary import clocks, entry_peaks, read_log, resources, stats, vision


def trace():
    return dict(dds_anchor=[[3., '1000000000', '3000000000']],
                dds_exact=[[3., [[0, 1000000, 2000000], [33000000, 35000000, 37000000]]]],
                times=[[3., [-1998000, -1962000]]], delays=[[3., [2000, 4000], [1000, 2000]]])


def test_exact_clocks_are_not_callback_estimates():
    source, intervals = clocks(trace())
    assert source == pytest.approx([1., 1.033])
    assert intervals[0] == pytest.approx([33., 34., 35., 36., 34., 35.])


@pytest.mark.parametrize('row', [[0, None, 2], [0, 3, 2], [0, 1, 2], [0, 2000, 3000]])
def test_invalid_or_shifted_dds(row):
    data = trace()
    data['dds_exact'][0][1][1] = row
    with pytest.raises(ValueError, match='DDS'):
        clocks(data)


def test_missing_timestamp_and_wrong_anchor():
    data = trace()
    data['times'][0][1].pop()
    with pytest.raises(ValueError, match='missing DDS'):
        clocks(data)
    data = trace()
    data['dds_anchor'][0][2] = '4000000000'
    with pytest.raises(ValueError, match='clock mismatch'):
        clocks(data)


def test_entry_peaks_use_first_running_and_source_interval_start():
    events = dict(entry=[], mode=[[1., 2, 'climb', 'running', ''],
                                  [1.2, 2, 'climb', 'running', ''],
                                  [1.4, 2, 'climb', 'preempted', 'preempted by home']])
    peaks = entry_peaks(events, [.949, .951, 1.119, 1.121, 1.4],
                        [[80]*3, [35, 34, 36], [31, 32, 52], [90]*3, [66]*3])
    assert peaks['climb']['source']['peaks_ms'] == [35]
    assert peaks['climb']['received']['peaks_ms'] == [34]
    assert peaks['climb']['take']['over_50ms'] == 1
    assert peaks['home_preemption']['source']['peaks_ms'] == [66]


def test_no_segment_is_a_return_and_not_a_missing_frame():
    rows = [[0, 'segment1', 'NO_SEGMENT', 0., 249.999, '17', 0, 0, 0, 0],
            [0, 'segment1', 'ok', 0., 250., '19', 0, 1, 0, 1],
            [0, 'segment1', 'RGBD_OR_MASK_TIMEOUT', -1, 0., None],
            [0, 'tensorrt_native', 'NO_DETECTION', 7., 1., '20']]
    result = vision([17, 18, 19], rows)
    assert result['tensorrt_native']['returned'] == 0
    seg = result['segment1']
    assert (seg['returned'], seg['missing'], seg['ontime']) == (2, 1, 1)
    assert seg['low_confidence'] == seg['board_position_valid'] == 1
    assert seg['board_valid'] == 0 and seg['inference_ms'] is None
    assert vision([17], rows, 2)['segment1']['inference_ms']['mean'] == 0.
    with pytest.raises(ValueError, match='duplicate return'):
        vision([17], rows + rows)
    with pytest.raises(ValueError, match='duplicate RGB'):
        vision([17, 17], rows)


def test_short_samples_and_input_cost():
    assert stats([]) == {'n': 0}
    assert stats([42])['p95'] == 42
    rows = [[1, .2, 50., 0, 0, 0, None, None, 6000, None, None, 45., 0,
             {'input': [70, 500], 'ros': [120, 100]}]]
    single = resources(rows, [(0, 2)], 6)
    assert single['ros_cpu_pct'] == 20 and single['peak_ros_pss_mib'] == 100
    assert resources(rows, [(2, 3)], 6)['ros_cpu_pct'] is None


@pytest.mark.parametrize('rows,reason', [
    ([], 'incomplete'), ([['begin', 0, 'baseline']], 'incomplete'),
    ([['halt', 'fault']], 'failed'), ([['end', 1, 'test', [], 1]], 'nonzero'),
    ([['complete']], 'CPU count'), ([['system', 'aarch64', 0], ['complete']], 'CPU count'),
    ([['system', 'aarch64', 6], ['complete']], 'missing sections')])
def test_invalid_runs(monkeypatch, rows, reason):
    monkeypatch.setattr(Path, 'open', lambda _: StringIO('\n'.join(map(json.dumps, rows))))
    with pytest.raises(ValueError, match=reason):
        read_log('synthetic.jsonl')


def test_cut_uses_exact_source_not_callback_count_or_gap_length():
    from profile_summary import entry_control

    data = trace()
    data['mode'] = [[1.095, 4, 'climb', 'preempted', 'preempted by home', 3]]
    data['dds_exact'][0][1].extend([[95000000, 96000000, 97000000],
                                    [127000000, 128000000, 129000000]])
    window = [[62.]*6, [32.]*6]
    data['profile'] = [[2]]
    legacy = entry_control(data, 1, window)
    assert legacy['control_ms_includes_home_preemptions'] and legacy['continuous_control_ms'] is None
    data['profile'] = [[3]]
    data['home_cut_dds'] = [[3., 4, '1100000000']]
    result = entry_control(data, 1, window)
    assert result['home_crossing_ms']['source']['max'] == 32.
    assert result['continuous_control_ms']['source']['over_50ms'] == 1
    for events in ([], [[3., 5, '1100000000']], [[3., 4, '1095000000']], [[3., 4, '1000000001']]):
        data['home_cut_dds'] = events
        with pytest.raises(ValueError, match='home cut'):
            entry_control(data, 1, window)


def test_direct_mode_capture_and_restoration():
    from types import SimpleNamespace
    from time import time_ns
    from jetson_profile import direct_timestamps

    msg = SimpleNamespace(mode='climb', status='preempted', message='preempted by home', run=3)
    stamp = time_ns()

    class Handle:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def take_message(self, *args):
            return msg, dict(source_timestamp=stamp, received_timestamp=stamp+1)

    sub = SimpleNamespace(handle=Handle(), msg_type=object, raw=False)
    probe = SimpleNamespace(watch=object(), mode_watch=sub, home_cuts=[])
    executor = SimpleNamespace(_take_subscription=object())
    original = executor._take_subscription
    with pytest.raises(RuntimeError):
        with direct_timestamps(executor, probe):
            assert executor._take_subscription(sub) is msg
            assert probe.home_cuts == [(3, str(stamp))]
            raise RuntimeError('interrupted')
    assert executor._take_subscription is original


def test_legacy_unstamped_timeout_is_not_a_return():
    timeout = [0, 'segment1', 'RGBD_OR_MASK_TIMEOUT', 0, 0, 'None', 0, 0, 0, 0]
    empty = [0, 'segment1', 'NO_SEGMENT', 0, 12., '17', 0, 0, 0, 0]
    result = vision([17, 18], [timeout, empty])['segment1']
    assert result['returned'] == result['missing'] == result['ontime'] == 1
    assert result['reasons'] == {'NO_SEGMENT': 1}
    with pytest.raises(ValueError, match='invalid vision source stamp'):
        vision([17], [timeout], version=3)


@pytest.mark.parametrize('stamp', ['None', None, '', 'bad', 0])
def test_malformed_result_stamp_is_rejected(stamp):
    with pytest.raises(ValueError, match='invalid vision source stamp'):
        vision([17], [[0, 'segment1', 'NO_SEGMENT', 0, 12., stamp, 0, 0, 0, 0]])


def test_warnings_use_callback_time_and_include_unstamped_errors():
    from profile_summary import vision_warnings

    timeout = [-1000001, 'segment1', 'RGBD_OR_MASK_TIMEOUT', -1, 0, None]
    groups = [(3., [timeout, [-1000000, 'tensorrt_native', 'STALE_RGB_INPUT', 0, 290, '17'],
                    [-500000, 'segment1', 'NO_SEGMENT', 13, 40, '18']]),
              (4., [[-2500000, 'segment1', 'RGBD_OR_MASK_TIMEOUT', 0, 0, 'None'],
                    [-500000, 'tensorrt_native', 'NO_DETECTION', 7, 30, '19']])]
    assert vision_warnings(groups, 2.) == {
        'before_ready': {'tensorrt_native': {}, 'segment1': {'RGBD_OR_MASK_TIMEOUT': 2}},
        'after_ready': {'tensorrt_native': {'STALE_RGB_INPUT': 1}, 'segment1': {}}}


def test_error_returns_are_counted_but_not_timed_as_inference():
    rows = [[0, 'tensorrt_native', 'STALE_RGB_INPUT', 0., 294., '17'],
            [0, 'tensorrt_native', 'DETECTED', 8., 25., '18'],
            [0, 'segment1', 'STALE_RGBD_RESULT', 0., 200., '17', 0, 0, 0, 0],
            [0, 'segment1', 'ok', 16., 41., '18', 1, 0, 0, 0]]
    result = vision([17, 18, 19], rows, 3)
    for backend, ms, ontime in [('tensorrt_native', 8., 1), ('segment1', 16., 2)]:
        rec = result[backend]
        assert (rec['returned'], rec['processed'], rec['missing'], rec['ontime']) == (2, 1, 1, ontime)
        assert rec['inference_ms']['mean'] == ms
        assert rec['end_to_end_ms']['n'] == 2
