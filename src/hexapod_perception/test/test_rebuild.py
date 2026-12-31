from io import BytesIO
from pathlib import Path
import sys
from types import SimpleNamespace
import zipfile

import numpy as np
import pytest

from hexapod_perception import rebuild_segmentation as builder
from hexapod_perception.rebuild_segmentation import (
    rebuild, read_tensor, verify_source, verify_layout,
)

SOURCE = Path(__file__).resolve().parents[1] / 'models/xiaolan_unified_seg.pt'


def test_pinned_archive_and_raw_storage():
    with SOURCE.open('rb') as stream:
        verify_source(stream)
        assert stream.tell() == 0
        with zipfile.ZipFile(stream) as archive:
            first = read_tensor(archive, (16, 3, 3, 3), np.dtype('<f2'), 0)
            assert first.dtype == np.float16 and first.flags.owndata
            for i in range(561):
                assert archive.getinfo(f'archive/data/{i}').file_size > 0
            with pytest.raises(ValueError, match='size mismatch'):
                read_tensor(archive, (2, 2), np.dtype('<f2'), 0)


def test_reject_invalid_digest_before_import_or_output(tmp_path):
    bad = tmp_path / 'input.pt'
    bad.write_bytes(b'unsupported')
    new = tmp_path / 'new.pt'
    with pytest.raises(ValueError, match='SHA256'):
        rebuild(bad, new)
    assert not new.exists()
    with pytest.raises(FileExistsError):
        rebuild(SOURCE, bad)
    assert bad.read_bytes() == b'unsupported'


def test_layout_and_nonfinite():
    with pytest.raises(ValueError, match='layout'):
        verify_layout([('x', (1,), np.dtype('<f2'), index) for index in range(561)])
    data = BytesIO()
    with zipfile.ZipFile(data, 'w') as archive:
        archive.writestr('archive/data/0', np.array([np.nan], dtype='<f2').tobytes())
    with zipfile.ZipFile(data) as archive:
        with pytest.raises(ValueError, match='non-finite'):
            read_tensor(archive, (1,), np.dtype('<f2'), 0)


def test_export_requires_locked_source_and_private_folder(tmp_path, monkeypatch):
    bad = tmp_path / 'input.pt'
    bad.write_bytes(b'other')
    output = tmp_path / 'new.pt'
    monkeypatch.setattr(builder, 'local_runtime', lambda: pytest.fail('unexpected export'))
    tmp_path.chmod(0o750)
    with pytest.raises(ValueError, match='directory'):
        builder.rebuild_engine(bad, output)
    tmp_path.chmod(0o700)
    with pytest.raises(ValueError, match='SHA256'):
        builder.rebuild_engine(bad, output)
    assert list(tmp_path.iterdir()) == [bad]
    monkeypatch.setattr(sys, 'argv', ['rebuild_segmentation', str(bad), '--tensorrt', '--verify-only'])
    with pytest.raises(SystemExit) as exc:
        builder.main()
    assert exc.value.code == 2


@pytest.mark.parametrize('suffix', ['.pt', '.onnx', '.engine'])
def test_export_no_overwrite(tmp_path, monkeypatch, suffix):
    output = tmp_path / 'new.pt'
    taken = output.with_suffix(suffix)
    taken.write_bytes(b'keep')
    monkeypatch.setattr(builder, 'rebuild', lambda *_: pytest.fail('unexpected rebuild'))
    with pytest.raises(FileExistsError):
        builder.rebuild_engine(SOURCE, output)
    assert taken.read_bytes() == b'keep'
    link = tmp_path / ('different' + suffix)
    link.symlink_to(tmp_path / 'missing')
    with pytest.raises(FileExistsError):
        builder.rebuild_engine(SOURCE, tmp_path / 'different.pt')
    assert link.is_symlink()


@pytest.mark.parametrize('wide,wrong', [(False, False), (True, False), (False, True), (True, True)])
def test_export_staged_private_checkpoint(tmp_path, monkeypatch, wide, wrong):
    size = (384, 640) if wide else (480, 640)
    output = tmp_path / 'new.pt'

    def fake_rebuild(source, path):
        assert source == SOURCE and path.parent.parent == tmp_path
        assert path.parent.stat().st_mode & 0o077 == 0
        path.write_bytes(b'fresh')

    class Model:
        def __init__(self, path, task):
            self.checkpoint = Path(path)
            assert task == 'segment' and self.checkpoint.read_bytes() == b'fresh'

        def export(self, **kwargs):
            assert kwargs == dict(format='engine', imgsz=size, half=True, dynamic=False,
                                  batch=1, workspace=.5, simplify=False, device=0,
                                  opset=17, verbose=False)
            for suffix in ('.onnx', '.engine'):
                dest = self.checkpoint.with_suffix(suffix)
                dest.write_bytes(suffix.encode())
                dest.chmod(0o664)

    def check_engine(path):
        assert path.read_bytes() == b'.engine' and path.stat().st_mode & 0o777 == 0o600
        assert not output.exists()
        return ((480, 640) if wide else (384, 640)) if wrong else size

    monkeypatch.setattr(builder, 'rebuild', fake_rebuild)
    monkeypatch.setattr(builder, 'local_runtime', lambda: SimpleNamespace(YOLO=Model))
    monkeypatch.setattr(builder, 'check_engine', check_engine)
    options = ['--for-848'] if wide else []
    monkeypatch.setattr(sys, 'argv', ['rebuild_segmentation', '--tensorrt', *options, str(SOURCE), str(output)])
    if wrong:
        with pytest.raises(SystemExit) as exc:
            builder.main()
        assert exc.value.code == 2 and not list(tmp_path.iterdir())
        return
    builder.main()
    assert {p.suffix: p.read_bytes() for p in tmp_path.iterdir()} == {
        '.pt': b'fresh', '.onnx': b'.onnx', '.engine': b'.engine'}
    assert all(p.stat().st_mode & 0o777 == 0o600 for p in tmp_path.iterdir())


@pytest.mark.parametrize('extra', [[], ['--verify-only'], ['--verify-only', '--tensorrt']])
def test_wide_requires_export(monkeypatch, extra):
    monkeypatch.setattr(builder, 'rebuild', lambda *a: pytest.fail('unexpected model load'))
    output = [] if '--verify-only' in extra else ['new.pt']
    monkeypatch.setattr(sys, 'argv', ['rebuild_segmentation', '--for-848', *extra, str(SOURCE), *output])
    with pytest.raises(SystemExit) as exc:
        builder.main()
    assert exc.value.code == 2
