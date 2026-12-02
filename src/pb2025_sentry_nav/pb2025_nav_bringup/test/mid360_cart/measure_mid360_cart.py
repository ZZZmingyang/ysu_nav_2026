#!/usr/bin/env python3
"""Measure one fresh cart run. Write evidence even when acceptance fails."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Trial(Node):
    def __init__(self, mode):
        super().__init__('measure_cart')
        self.mode = mode
        world = Path(get_package_share_directory('rmu_gazebo_simulator')) / 'resource/worlds/mid360_cart.sdf'
        scene = ET.parse(world)
        box = scene.find(".//model[@name='box']")
        self.center = np.fromstring(box.findtext('pose'), sep=' ')[:3]
        self.half = np.fromstring(box.findtext('link/collision/geometry/box/size'), sep=' ') / 2
        body = scene.find(".//model[@name='cart']/link")
        self.radius = float(body.findtext('collision/geometry/cylinder/radius'))
        self.heights = {name: float(body.findtext(f"sensor[@name='{name}']/pose").split()[2])
                        for name in ('upper', 'lower')}
        self.frames = {}
        self.valid_returns = {}
        self.maps = deque(maxlen=5)
        self.path = []
        self.first_contacts = []
        self.bumper_samples = 0
        self.floor_samples = 0
        self.last_contact_stamp = None
        self.max_contact_gap = 0.0
        self.driving = False
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        for sensor in ('upper', 'lower', 'observations'):
            topic = f'/bench/{sensor}' if sensor == 'observations' else f'/bench/{sensor}/points'
            self.create_subscription(PointCloud2, topic,
                                     lambda msg, s=sensor: self.cloud(s, msg), qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.grid, 5)
        self.create_subscription(Odometry, '/odom', self.odometry, 10)
        self.create_subscription(Contacts, '/bench/bumper', self.contact, 100)

    def cloud(self, source, msg):
        if self.driving:
            return
        expected_frame = 'base_link' if source == 'observations' else source
        assert msg.header.frame_id == expected_frame, (source, msg.header.frame_id)
        cloud = read_points(msg, field_names=['x', 'y', 'z'], skip_nans=False)
        # The stationary trial begins at the world origin with upright, coaxial sensors.
        x, y, z = cloud['x'], cloud['y'], cloud['z'] + self.heights.get(source, 0.0)
        hits = ((abs(x - self.center[0]) <= self.half[0] + 0.012) &
                (abs(y - self.center[1]) <= self.half[1] + 0.012) &
                (z >= 0.04) & (z <= self.center[2] + self.half[2] + 0.012))
        if source == 'upper':
            # Include the bottom edge for the claim that the upper unit misses the box.
            footprint = ((abs(x - self.center[0]) <= self.half[0] + 0.012) &
                         (abs(y - self.center[1]) <= self.half[1] + 0.012))
            assert not (footprint & (abs(z - self.center[2]) <= self.half[2] + 0.012)).any()
        t = stamp(msg.header)
        self.frames.setdefault(t, {})[source] = int(hits.sum())
        self.valid_returns.setdefault(t, {})[source] = int(
            (np.isfinite(x) & np.isfinite(y) & np.isfinite(z)).sum())

    def grid(self, msg):
        if self.driving:
            return
        assert msg.header.frame_id == 'odom'
        grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        row, col = np.nonzero(grid == 100)
        step = msg.info.resolution
        x = msg.info.origin.position.x + (col + 0.5) * step
        y = msg.info.origin.position.y + (row + 0.5) * step
        cells = ((abs(x - self.center[0]) <= self.half[0] + step / 2) &
                 (abs(y - self.center[1]) <= self.half[1] + step / 2))
        self.maps.append([stamp(msg.header), int(cells.sum())])

    def contact(self, msg):
        t = stamp(msg.header)
        if self.last_contact_stamp is not None:
            self.max_contact_gap = max(self.max_contact_gap, t - self.last_contact_stamp)
        self.last_contact_stamp = t
        self.bumper_samples += 1
        for pair in msg.contacts:
            names = [pair.collision1.name, pair.collision2.name]
            if any(s.startswith('floor::') for s in names):
                self.floor_samples += 1
            if any(s.startswith('box::') for s in names) and len(self.first_contacts) < 10:
                self.first_contacts.append([stamp(msg.header), *names])

    def odometry(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.path.append([stamp(msg.header), p.x, p.y, yaw])

    def wait(self, check, seconds, label):
        end = time.monotonic() + seconds
        while not check():
            if time.monotonic() > end:
                raise RuntimeError(f'Timeout waiting for {label}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def matched(self):
        return [(t, counts) for t, counts in sorted(self.frames.items()) if len(counts) == 3]

    def execute(self, report):
        self.wait(lambda: self.client.server_is_ready() and self.matched()
                  and self.maps and self.floor_samples > 0 and self.path,
                  50, 'both sensors, output, costmap, live bumper, odometry and Nav2')
        # Start both trials at a fixed offset from sensor and Nav2 readiness.
        # Startup maps can predate the first observation callback.
        sample_from = max(self.matched()[-1][0], self.maps[-1][0]) + 1.0
        self.wait(lambda: len(self.maps) == 5 and self.maps[0][0] >= sample_from
                  and len(self.matched()) >= 10 and self.matched()[-10][0] >= sample_from,
                  15, 'five maps and ten scans after startup')
        records = self.matched()[-10:]
        report.update(stationary_frames=records, local_lethal_cells=list(self.maps),
                      finite_returns=[self.valid_returns[t] for t, _ in records])
        assert all(self.valid_returns[t][s] > 0 for t, _ in records for s in ('upper', 'lower'))
        assert all(0.09 < b[0] - a[0] < 0.11 for a, b in zip(records, records[1:])), records
        assert all(c['upper'] == 0 and c['lower'] > 0 for _, c in records), records
        assert all(c['observations'] == (c['lower'] if self.mode == 'dual' else 0)
                   for _, c in records), records
        assert all((count > 0) == (self.mode == 'dual') for _, count in self.maps), self.maps
        assert all(math.hypot(x, y) < 0.01 and abs(yaw) < 0.01 for _, x, y, yaw in self.path)
        assert not self.first_contacts
        print(f"{self.mode}: stationary checks passed; sending goal", flush=True)
        self.driving = True
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'odom'
        goal.pose.pose.position.x = 3.0
        goal.pose.pose.orientation.w = 1.0
        start_floor = self.floor_samples
        sent = self.client.send_goal_async(goal)
        self.wait(sent.done, 10, 'goal acceptance')
        handle = sent.result()
        assert handle.accepted, 'goal rejected'
        result = handle.get_result_async()
        self.wait(lambda: result.done() or self.first_contacts, 100, 'goal or first box contact')
        if self.first_contacts and not result.done():
            cancel = handle.cancel_goal_async()
            self.wait(cancel.done, 5, 'cancellation after contact')
        self.wait(result.done, 10, 'action result')
        status = result.result().status
        path = np.array(self.path)
        # Signed planar clearance of the circular body from the axis-aligned box.
        excess = np.abs(path[:, 1:3] - self.center[:2]) - self.half[:2]
        clearance = np.linalg.norm(np.maximum(excess, 0), axis=1) + np.minimum(excess.max(axis=1), 0)
        goal_error = float(np.linalg.norm(path[-1, 1:3] - [3.0, 0.0]))
        report.update(action_status=int(status), min_clearance_m=float(clearance.min()-self.radius),
                      goal_error_m=goal_error, max_abs_y_m=float(np.abs(path[:, 2]).max()))
        assert self.floor_samples > start_floor and self.max_contact_gap < 0.1
        assert abs(self.last_contact_stamp - self.path[-1][0]) < 0.15
        if self.mode == 'dual':
            assert status == GoalStatus.STATUS_SUCCEEDED and goal_error <= 0.10
            assert not self.first_contacts and report['min_clearance_m'] > 0
            assert report['max_abs_y_m'] > self.half[1] + self.radius
        report['passed'] = True


def main():
    if not __debug__:
        raise RuntimeError("Run with Python assertions enabled for trial acceptance")
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['single', 'dual'])
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    trial = Trial(args.mode)
    report = dict(mode=args.mode, passed=False)
    try:
        trial.execute(report)
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        report.update(bumper_messages=trial.bumper_samples, floor_contacts=trial.floor_samples,
                      box_contacts=trial.first_contacts, max_contact_gap_s=trial.max_contact_gap,
                      trajectory=trial.path)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print({k: v for k, v in report.items() if k != 'trajectory'}, flush=True)
        trial.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
