"""Local static TensorRT adapter for the pinned four-class segmentation model."""
import json
import os
import stat

import numpy as np

VERSION = '8.3.235'
NAMES = {0: 'board', 1: 'platform_robot', 2: 'front_feature', 3: 'top_green_feature'}
SIZE = (480, 640)
WIDE_SIZE = (384, 640)
MAX_METADATA = 64 * 1024


def offline():
    os.environ['YOLO_OFFLINE'] = 'true'
    os.environ['YOLO_AUTOINSTALL'] = 'false'


def check_directory(directory, private=False):
    info = directory.lstat()
    if (not directory.is_absolute() or not stat.S_ISDIR(info.st_mode)
            or directory.resolve(strict=True) != directory or info.st_uid != os.getuid()
            or info.st_mode & (0o077 if private else 0o022)):
        raise ValueError('expected an absolute trusted directory owned by the current user')
    return info


def _unique_keys(entries):
    result = dict(entries)
    if len(result) != len(entries):
        raise ValueError('duplicate engine metadata key')
    return result


def check_engine(path, *, native=False, with_size=False):
    directory = check_directory(path.parent)
    info = path.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o022):
        raise ValueError('expected a trusted engine file owned by the current user')

    def no_links(name, flags):
        return os.open(name, flags | os.O_NOFOLLOW | os.O_NONBLOCK)

    with open(path, 'rb', opener=no_links) as stream:
        opened = os.fstat(stream.fileno())
        if (not os.path.samestat(info, opened) or info.st_mode != opened.st_mode
                or info.st_uid != opened.st_uid):
            raise ValueError('engine file changed during validation')
        if native and (stat.S_IMODE(directory.st_mode) != 0o700
                       or stat.S_IMODE(opened.st_mode) != 0o600):
            raise ValueError('native segmentation requires a 0700 directory and a 0600 engine')
        size = int.from_bytes(stream.read(4), 'little')
        if not 0 < size <= MAX_METADATA or info.st_size <= size + 4:
            raise ValueError('invalid TensorRT metadata length or missing engine payload')
        meta = json.loads(stream.read(size).decode('utf-8'), object_pairs_hook=_unique_keys)
        shape = _check_metadata(meta)
        if native:
            payload = stream.read()
            if len(payload) != info.st_size - size - 4:
                raise ValueError('engine changed while reading')
            return (shape, payload) if with_size else payload
        return shape


def _check_metadata(meta):
    args = meta.get('args') if isinstance(meta, dict) else None
    if (not isinstance(args, dict) or meta.get('task') != 'segment'
            or meta.get('names') != {str(i): name for i, name in NAMES.items()}
            or meta.get('imgsz') not in (list(SIZE), list(WIDE_SIZE))
            or any(type(n) is not int for n in meta['imgsz'])
            or meta.get('dynamic', False) is not False or meta.get('nms', False) is not False
            or type(meta.get('batch')) is not int or meta['batch'] != 1
            or type(args.get('batch')) is not int or args['batch'] != 1
            or args.get('dynamic') is not False or args.get('nms') is not False
            or args.get('half') is not True or args.get('int8') is not False):
        raise ValueError('expected static 480x640 or 384x640 batch-one FP16 segmentation metadata')
    return tuple(meta['imgsz'])


def output_shapes(size):
    if size not in (SIZE, WIDE_SIZE):
        raise ValueError('unsupported static segmentation size')
    h, w = size
    anchors = sum((h // stride) * (w // stride) for stride in (8, 16, 32))
    return {'output0': (1, 40, anchors), 'output1': (1, 32, h // 4, w // 4)}


def local_runtime():
    offline()
    import tensorrt
    import ultralytics

    if (tensorrt.__version__.split('.')[:2] != ['10', '3']
            or ultralytics.__version__ != VERSION):
        raise ValueError(f'requires local TensorRT 10.3 and ultralytics=={VERSION}')
    return ultralytics


def load_engine(path, device, segmenter, classes):
    if device != 'cuda:0':
        raise ValueError('TensorRT requires device:=cuda:0')
    size = check_engine(path)
    local_runtime()
    model = segmenter(str(path), classes, .15, size, device, 2, unpad_masks=True)
    source = (480, 848) if size == WIDE_SIZE else SIZE
    model(np.zeros((*source, 3), np.uint8))
    backend = model.model.predictor.model
    # FP16 internal kernels do not imply a half-precision input binding.
    bindings = {'images': (1, 3, *size), **output_shapes(size)}
    if (not backend.engine or backend.dynamic or backend.names != NAMES
            or {name: tuple(b.shape) for name, b in backend.bindings.items()} != bindings):
        raise RuntimeError('TensorRT warmup did not activate the expected static segmentation engine')
    return model
