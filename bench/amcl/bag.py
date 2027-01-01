"""Read a recording of tools/bag_run.sh without ROS:  uv run --no-project --with numpy --with mcap-ros2-support --with zstandard python ..."""
import glob
import io
import math
import os

import numpy as np
import zstandard
from mcap.reader import NonSeekingReader
from mcap_ros2.decoder import DecoderFactory

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def messages(folder, topics):
    for f in sorted(glob.glob(f'{folder}/bag/*.mcap*')):
        raw = open(f, 'rb')                                                                         # noqa: SIM115
        if f.endswith('.zstd'):
            raw = io.BufferedReader(zstandard.ZstdDecompressor().stream_reader(raw), 1 << 20)
        try:
            for _, channel, _, msg in NonSeekingReader(raw, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                    topics=topics, log_time_order=False):
                yield channel.topic, msg
        except Exception as e:                      # a file that is still being written ends in the middle of a record
            print(f'{f}: stopped at {type(e).__name__}')


def load_map(path):
    """occupied (bool, row 0 at the bottom), free, resolution, origin x, y."""
    info = dict(ln.split(':', 1) for ln in open(path) if ':' in ln)
    img = os.path.join(os.path.dirname(path), info['image'].strip().strip('"\''))
    b = open(img, 'rb').read()
    head, i = [], 0
    while len(head) < 4:                            # P5, width, height, maximum
        ln, i = b[i:b.index(b'\n', i)], b.index(b'\n', i) + 1
        head += ln.split(b'#')[0].split()
    w, h = int(head[1]), int(head[2])
    px = np.frombuffer(b, np.uint8, w * h, i).reshape(h, w)[::-1]
    o = [float(v) for v in info['origin'].strip().strip('[]').split(',')]
    return px < 90, px > 230, float(info['resolution']), o[0], o[1]
