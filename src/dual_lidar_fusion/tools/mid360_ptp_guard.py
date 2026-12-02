#!/usr/bin/env python3
"""Monitor a bench PTP master and four raw Livox streams without consuming driver packets."""

import argparse
import ipaddress
import json
from pathlib import Path
import re
import socket
import struct
import subprocess
import sys
import time


ETH_IP = 0x0800
SO_TIMESTAMPNS = 35  # Linux SO_TIMESTAMPNS_OLD; Humble on x86_64
BENCH_STREAMS = (('192.168.1.107', 56301), ('192.168.1.107', 56401),
                 ('192.168.1.10', 60001), ('192.168.1.10', 60003))
MASTER = re.compile(r'^\s*portState\s+MASTER\s*$', re.MULTILINE)


def parse_stream(value):
    try:
        address, port = value.rsplit(':', 1)
        if 1 <= int(port) <= 65535:
            return str(ipaddress.IPv4Address(address)), int(port)
    except ValueError:
        pass
    raise argparse.ArgumentTypeError('expected an IPv4 address and destination UDP port, IP:PORT')


def extract_packet(frame):
    if len(frame) < 14 or frame[12:14] != b'\x08\x00':
        return None
    if len(frame) < 34 or frame[14] >> 4 != 4 or frame[23] != 17:
        return None
    # Skip fragmented datagrams. The Livox packets used here fit in the Ethernet MTU.
    if struct.unpack_from('!H', frame, 20)[0] & 0x3fff:
        return None
    ip_size = (frame[14] & 15) * 4
    udp = 14 + ip_size
    if ip_size < 20 or len(frame) < udp + 44:
        return None
    _, port, length, _ = struct.unpack_from('!HHHH', frame, udp)
    payload = frame[udp + 8:]
    if struct.unpack_from('<H', payload, 1)[0] != length - 8:
        return None
    address = socket.inet_ntoa(frame[26:30])
    return (address, port), payload[11], struct.unpack_from('<Q', payload, 28)[0]


def kernel_stamp(ancillary):
    for level, kind, value in ancillary:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS:
            seconds, nanos = struct.unpack_from('@ll', value)
            return seconds * 1_000_000_000 + nanos
    return None


def master_active(pmc, master_socket):
    try:
        result = subprocess.run(
            [pmc, '-u', '-b', '0', '-s', str(master_socket), 'GET PORT_DATA_SET'],
            capture_output=True, text=True, timeout=.2, check=False)
        return result.returncode == 0 and bool(MASTER.search(result.stdout))
    except (OSError, subprocess.TimeoutExpired):
        return False


def monitor(args):
    streams = set(args.stream if args.stream else BENCH_STREAMS)
    if len(streams) != 4:
        raise SystemExit('Specify four distinct streams: a point and an IMU stream per LiDAR')
    seen = {}
    stable_since = None
    next_status = 0.
    next_master_check = 0.
    master = False
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETH_IP)) as capture:
        capture.bind((args.interface, 0))
        capture.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        capture.settimeout(.05)
        while True:
            try:
                frame, ancillary, _, _ = capture.recvmsg(160, 128)
            except TimeoutError:
                frame, ancillary = b'', []
            now = time.monotonic()
            if now >= next_master_check:
                master = master_active(args.pmc, args.master_socket)
                if not master:
                    stable_since = None
                next_master_check = now + .5
            decoded = extract_packet(frame)
            if decoded and decoded[0] in streams:
                stream, timestamp_type, stamp = decoded
                receive = kernel_stamp(ancillary)
                old = seen.get(stream)
                delta_ns = None if receive is None else receive - stamp
                valid = (timestamp_type == 1 and delta_ns is not None
                         and abs(delta_ns) <= args.max_skew_ms * 1_000_000
                         and 0 <= time.time_ns() - receive <= 200_000_000
                         and (old is None or stamp >= old[1]))
                seen[stream] = (now, stamp, valid, delta_ns)
                if not valid:
                    stable_since = None
            if now >= next_status:
                ready = master and all(stream in seen and now - seen[stream][0] < .15
                                       and seen[stream][2] for stream in streams)
                stable_since = ((stable_since if stable_since is not None else now)
                                if ready else None)
                state = {
                    'verified': stable_since is not None and now - stable_since >= 2.,
                    'monotonic': now,
                    'master': master,
                    'last_receive_minus_sample_ms': {
                        f'{address}:{port}': None if data[3] is None else data[3] / 1e6
                        for (address, port), data in sorted(seen.items())
                    },
                }
                destination = args.state.with_name(args.state.name + '.tmp')
                destination.write_text(json.dumps(state), encoding='utf-8')
                destination.replace(args.state)
                next_status = now + .1


def fresh_verification(path, now):
    try:
        state = json.loads(path.read_text(encoding='utf-8'))
        return (state['verified'] is True and state['master'] is True
                and 0 <= now - state['monotonic'] < .35)
    except (OSError, ValueError, TypeError, KeyError):
        return False


def publish(args):
    import rclpy
    from std_msgs.msg import Bool

    rclpy.init()
    node = rclpy.create_node('mid360_ptp_guard')
    publisher = node.create_publisher(Bool, args.topic, 5)
    node.create_timer(.1, lambda: publisher.publish(
        Bool(data=fresh_verification(args.state, time.monotonic()))))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(required=True)
    capture = actions.add_parser('capture', help='read-only monitor on the isolated radar network')
    capture.add_argument('--interface', required=True)
    capture.add_argument('--master-socket', required=True, type=Path)
    capture.add_argument('--state', required=True, type=Path)
    capture.add_argument('--stream', action='append', type=parse_stream, metavar='IP:PORT')
    capture.add_argument('--pmc', default='pmc')
    capture.add_argument('--max-skew-ms', type=int, default=20)
    capture.set_defaults(handler=monitor)
    relay = actions.add_parser('publish', help='publish the result on the same host')
    relay.add_argument('--state', required=True, type=Path)
    relay.add_argument('--topic', default='/lidar_fusion/sync_verified')
    relay.set_defaults(handler=publish)
    argv = sys.argv[1:]
    if argv[:1] == ['publish']:
        # ROS launch appends remappings such as __ns. Capture also runs on hosts without ROS.
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(args=sys.argv)[1:]
    args = parser.parse_args(argv)
    if getattr(args, 'max_skew_ms', 1) < 1:
        parser.error('max-skew-ms must be positive')
    args.handler(args)


if __name__ == '__main__':
    main()
