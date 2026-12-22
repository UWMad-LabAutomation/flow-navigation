#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Keep Gazebo's camera directly behind and above the robot, at a fixed pose in its frame.

Gazebo's own follow camera eases towards the robot with a fixed lag that no setting changes
(follow_pgain made no difference when measured), so it trails badly in turns. This script turns
that follow off and places the camera itself, 60 times a second, with the /gui/move_to/pose
service. That service is also a fixed-time flight, which behaves like a first-order lag of about
TAU seconds, so the camera is sent to where the robot will be TAU seconds ahead (from its
odometry velocity). The two cancel and the camera stays behind the robot through turns. The
first second is an eased flight in from wherever the camera was. Stop with Ctrl+C or
`./flow follow stop`. Use GZ_PARTITION to select between multiple open windows.
"""

import errno
import math
import os
from pathlib import Path
import re
import select
import socket
import subprocess
import sys
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.gui_camera_pb2 import GUICamera
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node
from google.protobuf import text_format

TAU = 0.55        # seconds the move_to/pose service lags behind its target (measured)
ARRIVE = 1.2      # seconds for the first flight in
RATE = 60.0       # camera updates per second
AIM_HEIGHT = 1.3  # the robot's raised top, metres above its base: the screen centre
SERVICE_TIMEOUT = 2000


def yaw_of(q):
    """Return the heading of a quaternion message."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def rotate(vector, angle):
    """Turn a 2D vector about the vertical axis."""
    c, s = math.cos(angle), math.sin(angle)
    return c * vector[0] - s * vector[1], s * vector[0] + c * vector[1]


def gazebo_window():
    """Match one of this user's GUIs to its server by Gazebo transport partition."""
    output = subprocess.run(['pgrep', '-u', str(os.getuid()), '-af', r'^gz sim( |$)'],
                            capture_output=True, text=True, check=False).stdout
    partition = os.environ.get('GZ_PARTITION')
    windows, worlds = [], {}
    for line in output.splitlines():
        pid, command = line.split(maxsplit=1)
        try:
            entries = Path(f'/proc/{pid}/environ').read_bytes().split(b'\0')
        except (FileNotFoundError, PermissionError):
            continue
        env = dict(os.fsdecode(e).split('=', 1) for e in entries
                   if e.startswith((b'GZ_PARTITION=', b'GZ_IP=')))
        key = env.get('GZ_PARTITION', '')
        if partition and partition != key:
            continue
        if command.startswith('gz sim gui'):
            windows.append((pid, env))
        if sdf := re.search(r'(\S+\.sdf)', command):
            worlds.setdefault(key, set()).add(sdf.group(1))
    if not windows:
        sys.exit('No matching Gazebo window. Start ./flow lab or check GZ_PARTITION.')
    if len(windows) != 1:
        sys.exit('Multiple Gazebo windows. Select one with GZ_PARTITION.')
    pid, env = windows[0]
    os.environ.update(env)
    paths = worlds.get(env.get('GZ_PARTITION', ''), set())
    return pid, next(iter(paths)) if len(paths) == 1 else None


def spawn_pose(path):
    """Return the robot's spawn x, y, z and yaw from the selected server's world."""
    if not path:
        return None
    with open(path) as stream:
        pose = re.search(r'<model name="flow_base">.*?<pose[^>]*>([^<]+)</pose>', stream.read(),
                         re.S)
    if not pose:
        return None
    values = [float(v) for v in pose.group(1).split()]
    return values[0], values[1], values[2], values[5]


def quaternion(yaw, pitch):
    """Return (x, y, z, w) turning by yaw about up, then pitching down by pitch."""
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def slerp(a, b, t):
    """Return the quaternion a turned a fraction t of the way to b."""
    dot = sum(p * q for p, q in zip(a, b))
    if dot < 0:
        b, dot = tuple(-q for q in b), -dot
    if dot > 0.9995:
        out = [p + t * (q - p) for p, q in zip(a, b)]
    else:
        theta = math.acos(dot)
        wa, wb = math.sin((1 - t) * theta), math.sin(t * theta)
        out = [wa * p + wb * q for p, q in zip(a, b)]
    norm = math.sqrt(sum(q * q for q in out))
    return tuple(q / norm for q in out)


class Stream:
    """Keep the newest message of a topic, read from the gz tool in a thread.

    A Python subscription would hold the interpreter lock when a message arrives and the
    service calls from this process would time out, so the messages come from a subprocess.
    """

    def __init__(self, topic, message_type):
        self.latest = None
        self.type = message_type
        self.process = subprocess.Popen(['stdbuf', '-oL', 'gz', 'topic', '-e', '-t', topic],
                                        stdout=subprocess.PIPE, text=True)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        """Collect lines up to each blank line and parse them as one message."""
        block = []
        for line in self.process.stdout:
            if line.strip():
                block.append(line)
                continue
            try:
                self.latest = text_format.Parse(''.join(block), self.type())
            except text_format.ParseError:
                pass
            block = []

    def close(self):
        """Stop the subprocess."""
        self.process.terminate()


class Camera:
    """Call the Gazebo window's camera services."""

    def __init__(self):
        self.node = Node()

    def stop_follow(self):
        """Switch Gazebo's own follow camera off."""
        ok, reply = self.node.request('/gui/follow', StringMsg(data=''), StringMsg, Boolean,
                                      SERVICE_TIMEOUT)
        return ok and reply.data

    def place(self, position, orientation):
        """Move the camera to a world position and (x, y, z, w) orientation."""
        message = GUICamera()
        message.pose.position.x, message.pose.position.y, message.pose.position.z = position
        (message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z,
         message.pose.orientation.w) = orientation
        ok, reply = self.node.request('/gui/move_to/pose', message, GUICamera, Boolean,
                                      SERVICE_TIMEOUT)
        return ok and reply.data


def robot_state(odom, spawn):
    """Return the robot's world x, y, z, yaw and its world velocity vx, vy and turn rate."""
    pose, twist = odom.pose, odom.twist
    dx, dy = rotate((pose.position.x, pose.position.y), spawn[3])
    yaw = spawn[3] + yaw_of(pose.orientation)
    vx, vy = rotate((twist.linear.x, twist.linear.y), yaw)
    return spawn[0] + dx, spawn[1] + dy, spawn[2] + pose.position.z, yaw, vx, vy, twist.angular.z


def camera_goal(state, offset, pitch, lead):
    """Return the camera pose for a robot state, with the robot's motion looked ahead."""
    x, y, z, yaw, vx, vy, turn = state
    x, y, yaw = x + vx * lead, y + vy * lead, yaw + turn * lead
    ox, oy = rotate(offset[:2], yaw)
    return (x + ox, y + oy, z + offset[2]), quaternion(yaw, pitch)


def follow(offset, spawn, control, pid):
    """Place the camera behind the robot until interrupted."""
    camera = Camera()
    if not camera.stop_follow():
        print('Gazebo did not answer. Is its window open?', file=sys.stderr)
        return 1
    odom, view = Stream('/model/flow_base/odometry', Odometry), Stream('/gui/camera/pose', Pose)
    pitch = math.atan2(offset[2] - AIM_HEIGHT, -offset[0])
    try:
        while odom.latest is None or view.latest is None:
            if select.select([control], [], [], .05)[0] or not Path(f'/proc/{pid}').exists():
                return 0
        start_at = view.latest.position
        start = ((start_at.x, start_at.y, start_at.z),
                 (view.latest.orientation.x, view.latest.orientation.y,
                  view.latest.orientation.z, view.latest.orientation.w))
        began = time.time()
        print('Following the robot. Ctrl+C or ./flow follow stop to end.')
        while Path(f'/proc/{pid}').exists():
            tick = time.time()
            goal = camera_goal(robot_state(odom.latest, spawn), offset, pitch, TAU)
            u = min(1.0, (tick - began) / ARRIVE)
            if u < 1.0:
                ease = 3 * u ** 2 - 2 * u ** 3
                position = tuple(s + (g - s) * ease for s, g in zip(start[0], goal[0]))
                goal = position, slerp(start[1], goal[1], ease)
            camera.place(*goal)
            delay = max(0.0, 1.0 / RATE - (time.time() - tick))
            if select.select([control], [], [], delay)[0]:
                break
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        odom.close()
        view.close()


def main(args):
    """Stop or replace only this checkout's helper for the selected GUI."""
    stop = args == ['stop']
    if not stop:
        offset = [float(v) for v in args] or [-1.25, 0.0, 2.8]
        if len(offset) != 3 or not all(map(math.isfinite, offset)):
            sys.exit('Expected three finite camera offsets.')
    pid, path = gazebo_window()
    if not stop:
        spawn = spawn_pose(path)
        if spawn is None:
            sys.exit('Could not identify a unique FLOW world for this window.')
    # Linux abstract sockets vanish on close. No process signals or stale PID files.
    directory = Path(__file__).resolve().parent.stat()
    address = f'\0flow-follow-{os.getuid()}-{directory.st_dev}-{directory.st_ino}-{pid}'
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as control:
        try:
            control.sendto(b'stop', address)
        except ConnectionRefusedError:
            pass
        if stop:
            return 0
        deadline = time.monotonic() + SERVICE_TIMEOUT / 1000 + 1
        while True:
            try:
                control.bind(address)
                break
            except OSError as error:
                if error.errno != errno.EADDRINUSE:
                    raise
                if time.monotonic() >= deadline:
                    sys.exit('Previous camera helper did not stop.')
                time.sleep(.05)
        return follow(offset, spawn, control, pid)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
