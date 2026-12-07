"""Read-only access to recorded bags, compressed or not (added 2026-11-29).

The nominal bags (experiments/data/nominal) are being rewritten with MCAP's
zstd chunk compression (`compress_nominal_bags.py`, storage preset
zstd_small). A chunk-compressed MCAP is still a normal rosbag2 bag: rosbag2's
mcap plugin decompresses chunk by chunk while reading. Every existing reader in
this repo (`rosbag2_py.StorageOptions(uri=..., storage_id='')`) therefore keeps
working unchanged. This module adds:

  - `mcap_compression(path)` / `bag_compression(bag_dir)`: which compression a
    bag's .mcap files use ('zstd', 'lz4' or '' for none), read from the first
    chunk record in the file header area (no full read, no marker files).
  - `open_reader(bag_dir, topics)`: a SequentialReader with a topic filter.
    With a filter, rosbag2 still decompresses every chunk but skips
    deserialising and returning other topics; ask for only what you need.
  - `iter_messages(bag_dir, topics, deserialize)`: (topic, msg_or_bytes, t_ns).
  - `bag_summary(bag_dir)`: duration, counts, sizes, compression.

CLI:
  python3 experiments/lib/bag_access.py info <bag_dir> [<bag_dir> ...]
  python3 experiments/lib/bag_access.py status [<campaign_dir>]   # compression per trial

Never decompress a bag to disk to read it (there is no space for that), never
write into experiments/data/nominal, and never run `zstd -d` on a .mcap: the
compression is inside the file's chunks, it is not a .zst file.
"""
import glob
import os
import struct
import sys
from typing import Iterable, Iterator, Optional, Tuple

MCAP_MAGIC = b'\x89MCAP0\r\n'
_OP_CHUNK = 0x06
_OP_DATA_END = 0x0F
_OP_FOOTER = 0x02


def mcap_compression(path: str, max_records: int = 4096) -> Optional[str]:
    """Compression of the first chunk in an MCAP file: 'zstd', 'lz4', '' (none,
    or no chunks), or None if the file is not MCAP / unreadable."""
    try:
        with open(path, 'rb') as f:
            if f.read(8) != MCAP_MAGIC:
                return None
            for _ in range(max_records):
                hdr = f.read(9)
                if len(hdr) < 9:
                    return ''
                op, length = hdr[0], struct.unpack('<Q', hdr[1:])[0]
                if op == _OP_CHUNK:
                    body = f.read(8 + 8 + 8 + 4 + 4)
                    (slen,) = struct.unpack('<I', body[28:32])
                    return f.read(slen).decode('utf-8', 'replace')
                if op in (_OP_DATA_END, _OP_FOOTER):
                    return ''
                f.seek(length, os.SEEK_CUR)
    except OSError:
        return None
    return ''


def bag_files(bag_dir: str):
    return sorted(glob.glob(os.path.join(bag_dir, '*.mcap')))


def bag_compression(bag_dir: str) -> Optional[str]:
    """'zstd' / 'lz4' / '' for a bag directory (None if it has no .mcap; 'mixed' if files differ)."""
    comps = {mcap_compression(p) for p in bag_files(bag_dir)}
    if not comps:
        return None
    return comps.pop() if len(comps) == 1 else 'mixed'


def _rosbag2():
    try:
        import rosbag2_py  # noqa: F401
        return rosbag2_py
    except ImportError as e:     # pragma: no cover
        raise ImportError('rosbag2_py not found: source /opt/ros/humble/setup.bash '
                          '(and ../autoware/install/setup.bash for Autoware message types)') from e


def open_reader(bag_dir: str, topics: Optional[Iterable[str]] = None):
    """SequentialReader on bag_dir (any rosbag2 storage, compressed or not),
    restricted to `topics` if given."""
    rb = _rosbag2()
    r = rb.SequentialReader()
    r.open(rb.StorageOptions(uri=bag_dir, storage_id=''), rb.ConverterOptions('cdr', 'cdr'))
    if topics:
        r.set_filter(rb.StorageFilter(topics=list(topics)))
    return r


def iter_messages(bag_dir: str, topics: Optional[Iterable[str]] = None,
                  deserialize: bool = True) -> Iterator[Tuple[str, object, int]]:
    """Yield (topic, message, t_ns). With deserialize=False the message is the raw CDR bytes."""
    r = open_reader(bag_dir, topics)
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if deserialize:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        cls = {}
    while r.has_next():
        topic, data, t = r.read_next()
        if deserialize:
            if topic not in cls:
                cls[topic] = get_message(types[topic])
            yield topic, deserialize_message(data, cls[topic]), t
        else:
            yield topic, data, t


def bag_summary(bag_dir: str) -> dict:
    import yaml
    meta = yaml.safe_load(open(os.path.join(bag_dir, 'metadata.yaml')))['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in meta['topics_with_message_count']}
    files = bag_files(bag_dir)
    return {
        'bag': bag_dir,
        'storage': meta.get('storage_identifier'),
        'compression': bag_compression(bag_dir),
        'size_bytes': sum(os.path.getsize(p) for p in files),
        'duration_s': round(meta['duration']['nanoseconds'] / 1e9, 1),
        'message_count': meta['message_count'],
        'topic_counts': counts,
    }


def _main(argv):
    if len(argv) < 2 or argv[1] not in ('info', 'status'):
        print(__doc__)
        return 2
    if argv[1] == 'info':
        for b in argv[2:]:
            s = bag_summary(b)
            print(f"{b}: {s['storage']} compression={s['compression'] or 'none'} "
                  f"{s['size_bytes'] / 1e9:.2f} GB {s['duration_s']} s {s['message_count']} msgs "
                  f"{len(s['topic_counts'])} topics")
        return 0
    root = argv[2] if len(argv) > 2 else os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__)))), 'experiments', 'data', 'nominal')
    tot = {}
    for bag in sorted(glob.glob(os.path.join(root, 'goal_*', 't*', 'rosbag'))):
        c = bag_compression(bag) or 'none'
        size = sum(os.path.getsize(p) for p in bag_files(bag))
        n, s = tot.get(c, (0, 0))
        tot[c] = (n + 1, s + size)
        print(f'{c:6s} {size / 1e9:6.2f} GB  {os.path.relpath(bag, root)}')
    for c, (n, s) in sorted(tot.items()):
        print(f'== {c}: {n} bags, {s / 1e9:.1f} GB')
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv))
