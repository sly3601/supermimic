"""Passive SYSU219 hardware and Gazebo 4/5 recorder. No launch, control publishers or service calls."""
import argparse
from collections import Counter, deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import struct
import time

import rclpy
import rosbag2_py as bag
import yaml
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
PKG = (ROOT.parent / 'ros2_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller')
GUIDE = 'sysu219_guide_controller'
SLOTS = {'4': 'B-14300', '5': 'S-14450'}
GAZEBO_SLOTS = {'4': 'C-14200', '5': 'S-14450'}
PINNED = {'B-14300': 'e7b63c5cc9477fa3b50323de42643b688c030c762323c84188171108aa19291a',
          'C-14200': '653f65b88c9b9ae38437805a60a30701caa4556c3eabc4c2e6fcf784e03b9224',
          'S-14450': '7035e8f4dc1f0d9cd953cd8a015bd72068252376222496e946523d20ba7ec1ba'}
ENTRY = re.compile(r'entered with policy key ([45]),.*?, AB checkpoint ([0-9a-f]{64})$')


CMD = '/joint_cmd_states'
JOINT = '/joint_states'
IMU = '/imu_sensor_broadcaster/imu'
DYNAMIC = '/dynamic_joint_states'
ACTIVE = '/trotting_active'
KEY = '/control_input'
TOPICS = {
    CMD: 'sensor_msgs/msg/JointState', JOINT: 'sensor_msgs/msg/JointState',
    IMU: 'sensor_msgs/msg/Imu', DYNAMIC: 'control_msgs/msg/DynamicJointState',
    KEY: 'control_input_msgs/msg/Inputs', '/trotting_motion_input': 'control_input_msgs/msg/Inputs',
    ACTIVE: 'std_msgs/msg/Empty', '/body_debug': 'std_msgs/msg/Float64MultiArray',
    '/tf': 'tf2_msgs/msg/TFMessage', '/rosout': 'rcl_interfaces/msg/Log',
    '/contact_shadow_inekf/contact_diagnostics': 'std_msgs/msg/Float64MultiArray',
    '/ppo/filtered_horizontal_velocity': 'visualization_msgs/msg/MarkerArray',
    '/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
}
for prefix in ('/shadow_inekf/', '/contact_shadow_inekf/'):
    TOPICS[prefix + 'pose'] = 'geometry_msgs/msg/PoseWithCovarianceStamped'
    TOPICS[prefix + 'twist'] = 'geometry_msgs/msg/TwistWithCovarianceStamped'
    TOPICS[prefix + 'diagnostics'] = 'std_msgs/msg/Float64MultiArray'
JOINTS = [f'{leg}_{part}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for part in ('hip', 'thigh', 'calf')]
KEY_TYPE = get_message(TOPICS[KEY])


def velocity_request(m):
    # Decode existing flat_v1 key axes for offline inspection only. A request
    # does not establish that the controller received or executed the command.
    if m.command & ~7 != 0x100:
        return ',,'
    def axis(bit, v):
        return min(1., max(-1., v)) if m.command & bit and math.isfinite(v) else 0.
    x, y, yaw = axis(1, m.ly), axis(2, m.lx), axis(4, m.rx)
    scale = .15 / max(1., math.hypot(x, y))
    return f'{x * scale},{y * scale},{-.30 * yaw}'


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def announce(*args):
    print('[AB]', *args, flush=True)


class TimestampExecutor(SingleThreadedExecutor):
    # Humble's stock executor discards info[1] after taking a message. Keep the
    # middleware timestamps in this listener only. Unsupported values stay 0.
    def _take_subscription(self, sub):
        with sub.handle:
            pair = sub.handle.take_message(sub.msg_type, sub.raw)
        if pair is None:
            return None
        data, info = pair
        def value(key):
            return (info.get(key) if isinstance(info, dict) else getattr(info, key, None)) or 0
        return data, value('source_timestamp'), value('received_timestamp')


def header_ns(topic, data):
    # These CDR messages have Header as their first field, after 4-byte encapsulation.
    if topic in (CMD, JOINT, DYNAMIC, IMU, '/diagnostics') or topic.endswith(('/pose', '/twist')):
        sec, nsec = struct.unpack_from('<iI' if data[1] & 1 else '>iI', data, 4)
        return sec * 1_000_000_000 + nsec
    return 0


class Session:
    def __init__(self, folder, topics, start, source):
        self.path = folder / datetime.now().strftime('pending_%Y%m%d_%H%M%S_%f')
        self.path.mkdir()
        self.writer = bag.SequentialWriter()
        self.writer.open(bag.StorageOptions(uri=str(self.path / 'streams'), storage_id='sqlite3',
                         max_bagfile_size=32 * 1024**2, max_cache_size=1024 * 1024),
                         bag.ConverterOptions('cdr', 'cdr'))
        for topic, typename in topics.items():
            self.writer.create_topic(bag.TopicMetadata(topic, typename, 'cdr'))
        self.counts = Counter()
        self.timing = None
        self.times = {}
        self.dds_stamped = Counter()
        self.control_events = 0
        self.invalid = Counter()
        self.ready = set()
        self.volume = self.lines = 0
        self.report = dict(start_ns=start, start_reason=source, events=[], entry_ns=None, policy_key=None, label=None, identity_verified=False)
        self.entered = False
        announce('记录开始', source, self.path)

    def write(self, topic, data, now, steady, source, received):
        self.writer.write(topic, data, now)
        self.counts[topic] += 1
        if topic in (CMD, JOINT, IMU):
            msg = deserialize_message(data, get_message(TOPICS[topic])) if topic not in self.ready else None
            if msg is not None:
                if topic == IMU:
                    q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
                    ok = all(map(math.isfinite, (q.w, q.x, q.y, q.z, w.x, w.y, w.z, a.x, a.y, a.z))) and (
                        .9 < math.hypot(q.w, q.x, q.y, q.z) < 1.1)
                else:
                    fields = [msg.position] if topic == CMD else [msg.position, msg.velocity, msg.effort]
                    ok = all(all(math.isfinite(v) for v in vals) and len(vals) == len(msg.name)
                             for vals in fields) and set(JOINTS).issubset(msg.name)
                if ok:
                    self.ready.add(topic)
                else:
                    self.invalid[topic] += 1
                if len(self.ready) == 3:
                    announce('实收字段检查通过，12 路目标角、实测角、关节速度、反馈力矩和 IMU 均有有效值')
                elif self.invalid[topic] == 10:
                    announce('注意，尚未收到有效的完整关节或传感器数据', topic)
        if source:
            self.dds_stamped[topic] += 1
        hdr = header_ns(topic, data)
        if hdr:
            stat = self.times.setdefault(topic, dict(first=hdr, last=0, max_gap_ns=0, non_increasing=0))
            if stat['last']:
                dt = hdr - stat['last']
                stat['max_gap_ns'] = max(stat['max_gap_ns'], dt)
                stat['non_increasing'] += int(dt <= 0)
            stat['last'] = hdr
        if self.lines % 150000 == 0:
            if self.timing:
                self.timing.close()
            self.volume += 1
            self.timing = (self.path / f'timing_{self.volume:03d}.csv').open('x', buffering=65536)
            self.timing.write('topic,index,bag_ns,steady_ns,dds_source_ns,dds_receive_ns,header_ns,command,lx,ly,rx,ry,key_vx_mps,key_vy_mps,key_wz_radps\n')
        axes = ',,,,,,,'
        if topic in (KEY, '/trotting_motion_input'):
            m = deserialize_message(data, KEY_TYPE)
            velocity = velocity_request(m) if topic != KEY else ',,'
            axes = f'{m.command},{m.lx},{m.ly},{m.rx},{m.ry},{velocity}'
            self.control_events += 1
        self.timing.write(f'{topic},{self.counts[topic]},{now},{steady},{source},{received},{hdr},{axes}\n')
        self.lines += 1
        if self.lines % 512 == 0:
            self.timing.flush()

    def finish(self, reason, now, sha, hw):
        # Humble finalizes metadata and drains its cache on writer destruction.
        self.writer = None
        if self.timing:
            self.timing.close()
        if not self.entered:
            # Only remove the staging directory created by this instance.
            shutil.rmtree(self.path)
            announce('没有进入 4/5 号，已丢弃临时站立记录')
            return
        counts = Counter()
        sizes = {}
        for db in sorted((self.path / 'streams').glob('*.db3')):
            sizes[db.name] = db.stat().st_size
            conn = sqlite3.connect(db.as_uri() + '?mode=ro', uri=True)
            try:
                counts.update(dict(conn.execute(
                    'SELECT topics.name,count(*) FROM messages JOIN topics ON topics.id=messages.topic_id '
                    'GROUP BY topics.name')))
            finally:
                conn.close()
        important = [CMD, JOINT, IMU, DYNAMIC, ACTIVE, KEY, '/rosout', '/ppo/filtered_horizontal_velocity', '/trotting_motion_input', '/body_debug', '/tf']
        missing = [name for name in important if not counts[name]]
        invalid = sorted({JOINT, CMD, IMU} - self.ready)
        self.report.update(end_ns=now, end_reason=reason, checkpoint_sha256_from_rosout=sha,
                           hardware_diagnostic_fields=hw, messages=dict(counts),
                           received=dict(self.counts), disk_counts_match=counts == self.counts,
                           header_times=self.times, dds_source_stamped=dict(self.dds_stamped),
                           input_rows=self.control_events, timing_rows=self.lines, no_valid_sample=invalid,
                           missing_topics=missing, sizes_bytes=sizes, environment=self.path.parent.name)
        temp = self.path / 'report.json.tmp'
        temp.write_text(json.dumps(self.report, ensure_ascii=False, indent=2) + '\n')
        temp.replace(self.path / 'report.json')
        prefix = 'slot' + str(self.report['policy_key']) if self.report['identity_verified'] else 'unverified'
        dst = self.path.with_name(prefix + '_' + self.path.name.split('_', 1)[1])
        if dst.exists():
            raise FileExistsError(dst)
        self.path.rename(dst)
        self.path = dst
        if not self.report['identity_verified']:
            announce('本次切入身份未确认或冲突，仅保留异常包')
        announce('已保存', self.path, '结束原因', reason, '各话题条数', dict(counts))
        if missing or invalid or counts != self.counts:
            announce('注意，记录存在缺项、无效数据或写盘数量不符，请保留原目录', missing, invalid)


class Capture:
    # Also exercised directly offline, with no ROS context or node.
    def __init__(self, gazebo):
        self.slots = GAZEBO_SLOTS if gazebo else SLOTS
        self.folder = ROOT / ('gazebo' if gazebo else 'hardware')
        self.folder.mkdir(exist_ok=True)
        if self.folder.resolve().parent != ROOT or not os.access(self.folder, os.W_OK):
            raise RuntimeError(f'采集目录不可用 {self.folder}')
        self.topics = dict(TOPICS)
        if gazebo:
            self.topics['/clock'] = 'rosgraph_msgs/msg/Clock'
            self.topics['/sysu219/gazebo_trim_contacts'] = 'std_msgs/msg/Float64MultiArray'
        self.types = {topic: get_message(name) for topic, name in self.topics.items()}
        config = yaml.safe_load((PKG / 'launch/flat_v1.yaml').read_text())
        self.stand = config[GUIDE]['ros__parameters']['stand_pos']
        self.session = None
        self.pre = deque(maxlen=1024)
        self.hw = []
        self.sha = None
        self.pose = 'unknown'
        self.quiet_since = None
        self.last_active = self.exit_key = self.enter_time = 0.
        self.last_joints = self.last_imu = 0.
        self.gyro = self.speed = float('inf')
        self.seen = set()
        self.last_key = 0
        self.last_seen = {}
    def begin(self, now, source):
        if self.session is None:
            self.session = Session(self.folder, self.topics, now, source)
            if source != 'stable_fixedstand':
                for entry in self.pre:
                    if entry[2] >= now - 120_000_000:
                        self.session.write(*entry)
            self.pre.clear()
            absent = [t for t in (CMD, JOINT, IMU, DYNAMIC, '/body_debug', '/tf')
                      if time.monotonic() - self.last_seen.get(t, 0.) > .25]
            if absent:
                announce('注意，站立时以下流未就绪', absent)
            else:
                announce('站立期间关节、IMU、动态状态、机身与 TF 话题正在更新')

    def enter(self, now, source, match=None):
        self.begin(now, 'no_confirmed_baseline')
        r = self.session.report
        if not self.session.entered:
            self.session.entered = True
            r.update(entry_ns=now, entry_reason=source)
            self.pose = 'active'
            self.enter_time = time.monotonic()
            self.exit_key = 0.
        if match:
            key, sha = match.groups()
            if self.sha is not None:
                r.update(identity_verified=False, label=None, identity_conflict=True)
                return
            self.sha = sha
            verified = PINNED[self.slots[key]] == sha
            r.update(policy_key=int(key), label=self.slots[key] if verified else None,
                     identity_verified=verified, entry_reason='controller_log', entry_ns=now)
            r['slot' + key + '_ns'] = now
            r['slot' + key + '_reason'] = 'controller_log'
            announce('切入', key, sha, '匹配' if verified else '身份不符，请保留原包')

    def finish(self, reason, now):
        if self.session:
            self.session.finish(reason, now, self.sha, self.hw)
        self.session = None
        self.quiet_since = None
        self.pose = 'stand' if reason == 'return_fixedstand' else 'unknown'
        self.last_key = 0
        self.sha = None
        self.gyro = self.speed = float('inf')
        self.last_joints = self.last_imu = 0.
        self.exit_key = self.last_active = self.enter_time = 0.
        self.pre.clear()

    def check_timeout(self):
        # Do not treat a momentary missing heartbeat as a legitimate return.
        now = time.monotonic()
        if self.session and self.session.entered:
            if self.exit_key and now - max(self.exit_key, self.last_active) > 0.45:
                self.finish('exit_key_and_heartbeat_stopped', time.time_ns())
            elif now - max(self.enter_time, self.last_active) > 5.0:
                self.finish('interrupted_heartbeat_timeout', time.time_ns())

    def stand_check(self, name, data, now, mono):
        msg = deserialize_message(data, self.types[name])
        if name == IMU:
            g = msg.angular_velocity
            self.gyro = max(abs(g.x), abs(g.y), abs(g.z))
            self.last_imu = mono
        elif name == JOINT:
            velocities = dict(zip(msg.name, msg.velocity))
            self.speed = max(abs(velocities.get(j, float('inf'))) for j in JOINTS)
            self.last_joints = mono
        else:
            pos = dict(zip(msg.name, msg.position))
            near = all(abs(pos.get(j, float('inf')) - target) < 0.10
                       for j, target in zip(JOINTS, self.stand))
            quiet = (near and mono - min(self.last_joints, self.last_imu) < .1
                     and self.speed < .30 and self.gyro < .15)
            if not quiet:
                self.quiet_since = None
                return
            t = stamp(msg)
            if self.quiet_since is None or t < self.quiet_since:
                self.quiet_since = t
            if t - self.quiet_since >= 200_000_000:
                self.begin(now, 'stable_fixedstand')

    def on_message(self, name, packet, clocks=None):
        now, steady = clocks or (time.time_ns(), time.monotonic_ns())
        mono = steady * 1e-9
        data, source, received = packet if isinstance(packet, tuple) else (packet, 0, 0)
        self.last_seen[name] = mono
        event = end = None
        if name not in self.seen:
            self.seen.add(name)
            if name in (JOINT, CMD, IMU, DYNAMIC):
                announce('已收到', name)
        if name == DYNAMIC and not hasattr(self, 'read_hw'):
            dynamic = deserialize_message(data, self.types[name])
            self.read_hw = True
            for joint, values in zip(dynamic.joint_names, dynamic.interface_values):
                if joint == 'hw_debug':
                    self.hw = list(values.interface_names)
            announce('动态状态中的 hw_debug 字段数', len(self.hw))
            if not self.hw and self.folder.name == 'hardware':
                announce('注意，未发现额外的 hw_debug 接口，将保留全部公开状态')
        if name == '/rosout':
            msg = deserialize_message(data, self.types[name])
            if not ('sysu219' in msg.name.lower() or 'controller_manager' in msg.name.lower()
                    or 'hardware' in msg.name.lower() or 'inekf' in msg.name.lower()):
                return
            if msg.name.endswith(GUIDE):
                if 'Switched from ' in msg.msg and ' to ' in msg.msg:
                    event = msg.msg
                    prev, dest = msg.msg.split('Switched from ', 1)[1].split(' to ', 1)
                    if prev == 'ppo_trotting':
                        end = 'return_fixedstand' if dest == 'fixed stand' else 'interrupted_' + dest
                    elif dest == 'fixed stand':
                        self.quiet_since = None
                        self.pose = 'stand'
                    elif dest != 'ppo_trotting':
                        end = 'left_stand'
                        self.pose = 'other'
                    elif dest == 'ppo_trotting':
                        self.enter(now, 'switch_only')
                if 'entered with policy key ' in msg.msg:
                    event = msg.msg
                    self.enter(now, 'entry_without_sha', ENTRY.search(msg.msg))
                if ('command replaced by' in msg.msg or '[ODOMETRY]' in msg.msg and '已切入' in msg.msg):
                    event, end = msg.msg, 'interrupted_controller'
        elif name == KEY:
            key = deserialize_message(data, self.types[name]).command
            if key and key != self.last_key:
                event = f'key_{key}'
                if key in (1, 2, 8):
                    if self.session and self.session.entered:
                        self.exit_key = mono
                    elif key == 2:
                        self.pose = 'unknown'
                    elif key == 8 and self.session:
                        end = 'crouch_without_policy'
            self.last_key = key
        elif name == ACTIVE:
            self.last_active = mono
            if not self.enter_time:
                # Never infer identity from a keyboard request or preload order.
                self.enter(now, 'heartbeat_only')
        elif not self.session and self.pose in ('stand', 'unknown') and name in (CMD, JOINT, IMU):
            self.stand_check(name, data, now, mono)
        if self.session:
            self.session.write(name, data, now, steady, source, received)
            if event:
                self.session.report['events'].append([now, event])
            if end:
                self.finish(end, now)
        else:
            self.pre.append((name, data, now, steady, source, received))


class Listener(Capture, Node):
    def __init__(self, gazebo):
        Node.__init__(self, 'run005_passive_capture', enable_rosout=False, start_parameter_services=False,
                      use_global_arguments=False)
        Capture.__init__(self, gazebo)
        qos = QoSProfile(depth=1024, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, cls in self.types.items():
            def callback_for(name):
                def receive(data):
                    self.on_message(name, data)
                return receive
            self.create_subscription(cls, topic, callback_for(topic), qos, raw=True)
        self.create_timer(0.05, self.check_timeout)
        announce('独立只读采集已启动，等待固定站立', self.folder)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gazebo', action='store_true', help='Separate simulation output directory')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Listener(args.gazebo)
    executor = TimestampExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish('listener_shutdown', time.time_ns())
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
