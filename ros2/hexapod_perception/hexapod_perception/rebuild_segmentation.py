"""Rebuild only the pinned Xiaolan segmentation model from raw tensor storage."""

import argparse
import hashlib
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import zipfile

import numpy as np

from .trt_engine import (NAMES, VERSION, SIZE, WIDE_SIZE, check_directory, check_engine,
                         local_runtime, offline)

SOURCE_SHA256 = '4c213640dc81177f2375d395226c15cd1e840f43dae5a5770e1989b039a27feb'
LAYOUT_SHA256 = 'a9d2bb70a6df45b11ab3ad89b92f7d36682bae6eeaa004bb0181d3624664b062'


def verify_source(stream):
    digest = hashlib.sha256()
    for chunk in iter(lambda: stream.read(1024 * 1024), b''):
        digest.update(chunk)
    if digest.hexdigest() != SOURCE_SHA256:
        raise ValueError('unsupported source SHA256, expected the pinned xiaolan_unified_seg.pt')
    stream.seek(0)


def verify_layout(layout):
    records = '\n'.join(f'{key}|{shape}|{dtype}|{index}' for key, shape, dtype, index in layout)
    if len(layout) != 561 or hashlib.sha256(records.encode()).hexdigest() != LAYOUT_SHA256:
        raise ValueError('unexpected segmentation tensor layout')


def read_tensor(archive, shape, dtype, index):
    name = f'archive/data/{index}'
    info = archive.getinfo(name)
    if info.file_size != math.prod(shape) * dtype.itemsize:
        raise ValueError(f'tensor size mismatch at {index}')
    values = np.frombuffer(archive.read(info), dtype=dtype).reshape(shape).copy()
    if not np.isfinite(values).all():
        raise ValueError(f'non-finite tensor at {index}')
    return values


def rebuild(source, output=None):
    if output is not None and (output.exists() or output.is_symlink()):
        raise FileExistsError('output already exists')
    # Hash and read the very same handle. Only numbered tensor records are read,
    # never the source archive's Python object metadata.
    with source.open('rb') as stream:
        verify_source(stream)
        offline()
        import torch
        import ultralytics
        from ultralytics.nn.tasks import SegmentationModel, yaml_model_load

        if ultralytics.__version__ != VERSION:
            raise ValueError(f'requires trusted local ultralytics=={VERSION}')
        config_path = Path(ultralytics.__file__).parent / 'cfg/models/11/yolo11-seg.yaml'
        cfg = yaml_model_load(config_path)
        cfg.update(scale='n', nc=4)
        net = SegmentationModel(cfg, ch=3, nc=4, verbose=False)
        types = {torch.int64: np.dtype('<i8'), torch.float32: np.dtype('<f2')}
        layout = [(key, tuple(param.shape), types[param.dtype], i)
                  for i, (key, param) in enumerate(net.state_dict().items())]
        verify_layout(layout)
        with zipfile.ZipFile(stream, 'r') as archive:
            state = {key: torch.from_numpy(read_tensor(archive, shape, dtype, i))
                     for key, shape, dtype, i in layout}

    net.load_state_dict(state, strict=True)
    net.names = NAMES.copy()
    net.eval()
    with torch.no_grad():
        out = net(torch.zeros(1, 3, 320, 320))
        if not torch.isfinite(out[0]).all() or not torch.isfinite(out[1][-1]).all():
            raise ValueError('non-finite segmentation warmup result')
    if output is not None:
        with output.open('xb') as dest:
            torch.save({'model': net.half().eval(), 'train_args': {'task': 'segment', 'imgsz': 640},
                        'version': ultralytics.__version__}, dest)


def rebuild_engine(source, output, *, for_848=False):
    """Export only a freshly rebuilt checkpoint, with no overwrites by the exporter."""
    if output.suffix != '.pt':
        raise ValueError('expected a .pt output path')
    size = WIDE_SIZE if for_848 else SIZE
    output = output.absolute()
    check_directory(output.parent, private=True)
    paths = [output.with_suffix(ext) for ext in ('.pt', '.onnx', '.engine')]
    if any(path.exists() or path.is_symlink() for path in paths):
        raise FileExistsError('a .pt, .onnx or .engine output already exists')
    with TemporaryDirectory(dir=output.parent) as folder:
        checkpoint, onnx, engine = staged = [Path(folder) / path.name for path in paths]
        rebuild(source, checkpoint)
        runtime = local_runtime()
        model = runtime.YOLO(str(checkpoint), task='segment')
        model.export(format='engine', imgsz=size, half=True, dynamic=False, batch=1,
                     workspace=.5, simplify=False, device=0, opset=17, verbose=False)
        if any(p.is_symlink() or not p.is_file() or not p.stat().st_size for p in staged):
            raise ValueError('incomplete local TensorRT export')
        for item in staged:
            item.chmod(0o600)
        if check_engine(engine) != size:
            raise ValueError('exported TensorRT dimensions do not match the requested size')
        for item, path in zip(staged, paths):
            os.link(item, path, follow_symlinks=False)  # Fails if a destination appeared.
    return paths


def main():
    parser = argparse.ArgumentParser(description=(
        'Offline rebuild for the pinned xiaolan_unified_seg.pt only. '
        'Requires trusted local PyTorch and ultralytics==8.3.235.'))
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path, nargs='?', help='new .pt path, never overwritten')
    parser.add_argument('--verify-only', action='store_true',
                        help='run all checks and the CPU forward pass without writing a file')
    parser.add_argument('--tensorrt', action='store_true',
                        help='also export new .onnx and .engine files in a private directory')
    parser.add_argument('--for-848', action='store_true',
                        help='export a static 384x640 engine for 848x480 images only')
    args = parser.parse_args()
    if args.for_848 and not args.tensorrt:
        parser.error('--for-848 requires --tensorrt')
    if args.tensorrt and args.verify_only:
        parser.error('--tensorrt requires a new .pt output')
    if args.verify_only == (args.output is not None):
        parser.error('specify either an output file or --verify-only')
    if args.output is not None and args.output.suffix != '.pt':
        parser.error('expected a .pt output path')
    try:
        if args.tensorrt:
            outputs = rebuild_engine(args.source, args.output, for_848=args.for_848)
        else:
            rebuild(args.source, args.output)
            outputs = [args.output] if args.output is not None else []
    except (OSError, ImportError, ValueError, KeyError, zipfile.BadZipFile) as exc:
        parser.error(str(exc))
    print('Verified 561 tensors and segmentation forward pass.')
    for output in outputs:
        print(f'Created {output}')
