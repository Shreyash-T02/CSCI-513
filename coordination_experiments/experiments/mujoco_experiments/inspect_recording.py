#!/usr/bin/env python3
"""Inspect complete chunks in a ROS 1 bag prefix without requiring its end index."""

import argparse
from collections import Counter
from io import BytesIO
import json
from pathlib import Path

from rosbags.rosbag1.reader import Header, ReaderError, RecordType, decompressors, read_uint32


def inspect(path):
    connections, counts, chunks = {}, Counter(), 0
    with Path(path).open('rb') as stream:
        if stream.readline() != b'#ROSBAG V2.0\n':
            raise ValueError('Expected ROS 1 bag version 2')
        bag = Header.read(stream, RecordType.BAGHEADER)
        expected = bag.get_uint32('conn_count')
        stream.seek(read_uint32(stream), 1)
        while True:
            try:
                header = Header.read(stream)
                size = read_uint32(stream)
                payload = stream.read(size)
            except ReaderError:
                break
            if len(payload) != size:
                break
            if header.get_uint8('op') != RecordType.CHUNK:
                continue
            if header.get_uint32('size') > 128 * 1024 * 1024:
                raise ValueError('Refusing an unexpectedly large decompressed chunk')
            chunks += 1
            chunk = BytesIO(decompressors[header.get_string('compression')](payload))
            while chunk.tell() < chunk.getbuffer().nbytes:
                sub = Header.read(chunk)
                length = read_uint32(chunk)
                data = chunk.read(length)
                if len(data) != length:
                    raise ValueError('Truncated record within complete chunk')
                op = sub.get_uint8('op')
                if op == RecordType.CONNECTION:
                    meta = Header.read(BytesIO(length.to_bytes(4, 'little') + data))
                    connections[sub.get_uint32('conn')] = {'topic': sub.get_string('topic'),
                                                           'type': meta.get_string('type')}
                elif op == RecordType.MSGDATA:
                    counts[sub.get_uint32('conn')] += 1
    return {'file': str(path), 'expected_connections': expected,
            'connections_seen': len(connections), 'all_connections_seen': len(connections) == expected,
            'complete_chunks_read': chunks,
            'topics': [{**entry, 'messages_in_sample': counts[key]} for key, entry in connections.items()],
            'has_cloud_or_depth_topic': any('PointCloud' in x['type'] or 'depth' in x['topic'].lower()
                                            for x in connections.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path, nargs='+')
    parser.add_argument('--out', type=Path, default=Path('results/dataset_audit.json'))
    args = parser.parse_args()
    report = [inspect(path) for path in args.recording]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
