"""Exercise the installed ROS 2 node with time-controlled CustomMsg inputs."""

import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


MS = 1_000_000
BASE = 1_700_000_000_000_000_000
WINDOW = 50 * MS


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def packet(window, secondary=False, *, malformed=False):
    msg = CustomMsg()
    msg.header.frame_id = 'agras_mid360' if secondary else 'front_mid360'
    msg.timebase = BASE + window * WINDOW + (15 if secondary else 5) * MS
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(msg.timebase, 1_000_000_000)
    msg.points = [
        CustomPoint(x=1.0 if secondary else 5.0, tag=9 if secondary else 7, line=2,
                    reflectivity=50, offset_time=offset)
        for offset in (0, 2**32 - 1 if malformed else 20 * MS)
    ]
    msg.point_num = len(msg.points)
    return msg


def assert_mirror(cloud, mirror):
    assert mirror.header == cloud.header
    assert mirror.width == cloud.point_num and mirror.height == 1
    assert mirror.point_step == 26 and mirror.row_step == 26 * cloud.point_num
    assert [(f.name, f.offset, f.datatype, f.count) for f in mirror.fields] == [
        ('x', 0, PointField.FLOAT32, 1),
        ('y', 4, PointField.FLOAT32, 1),
        ('z', 8, PointField.FLOAT32, 1),
        ('intensity', 12, PointField.FLOAT32, 1),
        ('tag', 16, PointField.UINT8, 1),
        ('line', 17, PointField.UINT8, 1),
        ('timestamp', 18, PointField.FLOAT64, 1),
    ]
    assert list(struct.iter_unpack('<ffffBBd', mirror.data)) == [
        (p.x, p.y, p.z, float(p.reflectivity), p.tag, p.line, float(cloud.timebase + p.offset_time))
        for p in cloud.points
    ]


def test_mode(mode, *, use_default=False, mirror_enabled=True):
    ns = f'/test_fusion_{mode}'
    node = rclpy.create_node(f'tester_{mode}')
    received, previews, diagnostics = [], [], []
    mirrors = {}
    mirror_topic = 'output_cloud' if mode == 'dual' else 'livox/lidar_fused/pointcloud'
    mirror_path = ns + '/' + mirror_topic
    primary = node.create_publisher(CustomMsg, ns + '/livox/lidar', 16)
    secondary = node.create_publisher(CustomMsg, ns + '/agras/livox/lidar', 16)
    gate = node.create_publisher(Bool, ns + '/lidar_fusion/sync_verified', 5)
    node.create_subscription(CustomMsg, ns + '/livox/lidar_fused', received.append, 16)
    node.create_subscription(PointCloud2, ns + '/livox/lidar_fused_preview',
                             previews.append, qos_profile_sensor_data)
    node.create_subscription(
        PointCloud2, mirror_path,
        lambda msg: mirrors.update({stamp_ns(msg.header.stamp): msg}), qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, ns + '/lidar_fusion/diagnostics', diagnostics.append, 10)
    broadcaster = StaticTransformBroadcaster(node)
    tf = TransformStamped()
    tf.header.frame_id = 'front_mid360'
    tf.child_frame_id = 'agras_mid360'
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = 1., 2., 3.
    tf.transform.rotation.z = math.sqrt(.5)
    tf.transform.rotation.w = math.sqrt(.5)

    def wait_for(predicate, seconds=6):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.015)
            if predicate():
                return
            assert proc.poll() is None, 'fusion process exited during test'
        raise AssertionError('condition timed out')

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)

    def frames(start, end, *, agras=True, verified=False):
        for index in range(start, end):
            if verified:
                gate.publish(Bool(data=True))
                pump(.015)
            primary.publish(packet(index))
            if agras:
                secondary.publish(packet(index, True))
            pump(.035)

    with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryFile(mode='w+') as log:
        params = Path(directory) / 'test.yaml'
        params.write_text(
            '/**:\n  ros__parameters:\n    secondary_time_offset_ns: -5000000\n'
            '    max_wait_ms: 180\n    sync_timeout_ms: 350\n', encoding='utf-8')
        command = ['ros2', 'launch', 'dual_lidar_fusion', 'fusion.launch.py',
                   f'namespace:={ns}', f'params_file:={params}']
        if not use_default:
            command.append(f'mode:={mode}')
        if mirror_enabled:
            command.append('publish_pointcloud2:=true')
        if mode == 'dual':
            command.append(f'pointcloud2_topic:={mirror_topic}')
        proc = subprocess.Popen(
            command,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            wait_for(lambda: primary.get_subscription_count() and
                     (mode == 'single' or secondary.get_subscription_count() and gate.get_subscription_count()))
            if mirror_enabled:
                wait_for(lambda: node.count_publishers(mirror_path) == 1)
            else:
                assert node.count_publishers(mirror_path) == 0
            if mode != 'single':
                wait_for(lambda: node.count_subscribers('/tf_static') > 0)
                broadcaster.sendTransform(tf)
                pump(.15)
            frames(0, 5)
            pump(.2)
            if mode == 'dual':
                wait_for(lambda: bool(previews))
            if mode == 'single':
                assert received and not previews
                assert all(p.tag == 7 for m in received for p in m.points)
            elif mode == 'dual':
                assert not received and not mirrors and previews
            else:
                assert received and all(p.tag == 7 for m in received for p in m.points)

            if mode != 'single':
                # With the secondary clock correction, the preview should interleave
                # primary at +5/+25 ms with secondary at +10/+30 ms inside each window.
                if mode == 'dual':
                    assert previews[0].point_step == 26
                    preview_times = [p[-1] for p in struct.iter_unpack('<ffffBBd', previews[0].data)]
                    t0 = stamp_ns(previews[0].header.stamp)
                    assert preview_times == [float(t0 + offset) for offset in (0, 5*MS, 20*MS, 25*MS)]
                frames(5, 10, verified=True)
                wait_for(lambda: any(m.point_num == 4 for m in received))
                dual = next(m for m in received if m.point_num == 4)
                assert [p.offset_time for p in dual.points] == [0, 5*MS, 20*MS, 25*MS]
                assert [p.tag for p in dual.points] == [7, 9, 7, 9]
                assert all(p.line == 2 and p.reflectivity == 50 for p in dual.points)
                assert all(math.isclose(value, expected, abs_tol=1e-5) for value, expected in
                           zip((dual.points[1].x, dual.points[1].y, dual.points[1].z), (1., 3., 3.)))
                wait_for(lambda: dual.timebase in mirrors)
                assert_mirror(dual, mirrors[dual.timebase])

                count = len(received)
                frames(10, 15, agras=False, verified=True)
                pump(.2)
                # Strict dual waits. Auto progresses on the primary.
                assert len(received) > count if mode == 'auto' else len(received) == count
                if mode == 'auto':
                    assert all(m.point_num == 2 for m in received[count:])
                    fallback = received[-1]
                    wait_for(lambda: fallback.timebase in mirrors)
                    assert_mirror(fallback, mirrors[fallback.timebase])
                count = len(received)
                frames(15, 20, verified=True)
                wait_for(lambda: any(m.point_num == 4 for m in received[count:]))

                # Expire the verification heartbeat while both inputs still publish.
                pump(.4)
                count = len(received)
                frames(20, 25)
                pump(.2)
                assert all(m.point_num == 2 for m in received[count:])
                if mode == 'auto':
                    assert len(received) > count
                if mode == 'dual':
                    # A point from an input frame may belong to the next common window.
                    long_frame = packet(25)
                    long_frame.points.append(CustomPoint(x=5., tag=7, offset_time=60 * MS))
                    long_frame.point_num = 3
                    primary.publish(long_frame)
                    secondary.publish(packet(25, True))
                    pump(.02)
                    secondary.publish(packet(26, True))
                    pump(.02)
                    primary.publish(packet(27))
                    secondary.publish(packet(27, True))
                    cross_base = BASE + 26 * WINDOW + 10 * MS
                    wait_for(lambda: any(stamp_ns(m.header.stamp) == cross_base for m in previews))
                    cross = next(m for m in previews if stamp_ns(m.header.stamp) == cross_base)
                    assert [p[4] for p in struct.iter_unpack('<ffffBBd', cross.data)] == [9, 7, 9]

                secondary.publish(packet(29, True, malformed=True))
                secondary.publish(packet(0, True))  # stale/rollback
                secondary.publish(packet(400, True))  # implausible forward step
                wait_for(lambda: diagnostics and any(
                    e.key == 'secondary.rejected_frames' and int(e.value) >= 3
                    for e in diagnostics[-1].status[0].values), seconds=4)

            if mirror_enabled:
                assert received
                wait_for(lambda: received[-1].timebase in mirrors)
                outputs = {msg.timebase: msg for msg in received}
                assert mirrors.keys() <= outputs.keys()
                for stamp, mirror in mirrors.items():
                    assert_mirror(outputs[stamp], mirror)
            else:
                assert not mirrors
                assert node.count_publishers(mirror_path) == 0

            previous_end = -1
            for msg in received:
                assert msg.header.frame_id == 'front_mid360'
                assert msg.timebase > previous_end
                assert stamp_ns(msg.header.stamp) == msg.timebase and msg.point_num == len(msg.points)
                offsets = [p.offset_time for p in msg.points]
                assert offsets[0] == 0 and offsets == sorted(offsets) and offsets[-1] < WINDOW
                previous_end = msg.timebase + offsets[-1]
            print(f'PASS {mode}: publication, TF, timestamps, fallback, mirror={mirror_enabled}',
                  flush=True)
        except BaseException:
            log.seek(0)
            print(log.read())
            raise
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            node.destroy_node()


if __name__ == '__main__':
    rclpy.init()
    try:
        test_mode('single')
        test_mode('single', mirror_enabled=False)
        test_mode('dual')
        test_mode('auto', use_default=True)
    finally:
        rclpy.shutdown()
