# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Display the latest Gemini optical depth without blocking the simulator."""

import math
import time

import numpy as np
from PyQt5.QtCore import QPoint, QRect, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QLinearGradient, QPainter, QPen
from PyQt5.QtWidgets import QApplication, QWidget
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robot_navigation.isaac_inputs import image_metres
from sensor_msgs.msg import Image


# Fixed metric colors make a moving obstacle comparable across frames.
COLORS = ('#fff4be', '#ffad46', '#ed5858', '#ac429a', '#5859c1', '#2277ae', '#124563')
VOID = '#060a10'


class DepthView(QWidget):
    """Keep one frame. The cursor reads metres directly from the source image."""

    def __init__(self, node):
        """Subscribe with a one-frame queue so a paused viewer cannot back up the camera."""
        super().__init__()
        self.node = node
        self.far = node.declare_parameter('far', 6.).value
        self.near = node.declare_parameter('near', .25).value
        if not 0 < self.near < self.far < math.inf:
            raise ValueError('Depth display needs 0 < near < far')
        self.setWindowTitle('FLOW  ·  Orbbec Gemini 335L  ·  Depth')
        self.resize(720, 496)
        self.setMinimumSize(480, 344)
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)
        self.latest = self.cursor_pos = None
        self.received = 0.
        self.lut = [QColor(VOID).rgb()]
        for x in np.linspace(0, len(COLORS)-1, 255):
            i = min(int(x), len(COLORS)-2)
            a, b = QColor(COLORS[i]), QColor(COLORS[i+1])
            rgb = [round(u+(v-u)*(x-i)) for u, v in zip(a.getRgb(), b.getRgb())]
            self.lut.append(QColor(*rgb).rgb())
        node.create_subscription(Image, '/camera/depth/image_raw', self._receive,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(16)

    def _poll(self):
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.node, timeout_sec=0.)
        if self.received and time.monotonic()-self.received > 1.:
            self.received = 0.
            self.update()

    def _receive(self, msg):
        try:
            z = image_metres(msg)
        except ValueError as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        pixels = (z-self.near)*(254./(self.far-self.near)) + 1.
        np.clip(pixels, 1., 255., out=pixels)
        pixels[~np.isfinite(z) | (z <= 0)] = 0
        indices = np.ascontiguousarray(pixels, dtype=np.uint8)
        frame = QImage(indices.data, msg.width, msg.height, indices.strides[0],
                       QImage.Format_Indexed8).copy()
        frame.setColorTable(self.lut)
        self.latest = z, frame
        self.received = time.monotonic()
        self.update()

    def mouseMoveEvent(self, event):  # noqa: N802
        """Measure the pixel under the pointer."""
        self.cursor_pos = event.pos()
        self.update()

    def leaveEvent(self, event):  # noqa: N802
        """Return the crosshair to the center."""
        self.cursor_pos = None
        self.update()

    def keyPressEvent(self, event):  # noqa: N802
        """Close just this window."""
        if event.key() in (Qt.Key_Escape, Qt.Key_Q):
            self.close()
        else:
            super().keyPressEvent(event)

    def paintEvent(self, event):  # noqa: N802
        """Draw at native aspect ratio with a fixed depth scale, including unknown returns."""
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor('#101820'))
        p.setPen(QColor('#dfeaf0'))
        p.drawText(16, 25, 'GEMINI 335L    /    OPTICAL DEPTH')
        if self.latest is None:
            p.drawText(self.rect(), Qt.AlignCenter, 'Waiting for /camera/depth/image_raw')
            return
        z, image = self.latest
        size = image.size().scaled(w, h-88, Qt.KeepAspectRatio)
        view = QRect(QPoint(0, 0), size)
        view.moveCenter(QPoint(w//2, (h-10)//2))
        p.drawImage(view, image)
        status = 'LIVE' if self.received else 'NO NEW FRAMES'
        p.setPen(QColor('#62e3ba' if self.received else '#ffbc60'))
        p.drawText(QRect(10, 0, w-26, 38), Qt.AlignRight | Qt.AlignVCenter,
                   f'{image.width()} × {image.height()}      {status}')
        cur = self.cursor_pos
        if cur is None or not view.contains(cur):
            cur = view.center()
        x = (cur.x()-view.x())*image.width()//view.width()
        y = (cur.y()-view.y())*image.height()//view.height()
        value = z[y, x]
        label = f'{value:.3f} m' if math.isfinite(value) and value > 0 else 'No return'
        for color, width in [('#101820', 3), ('#ffffff', 1)]:
            p.setPen(QPen(QColor(color), width))
            for d in (-1, 1):
                p.drawLine(cur+QPoint(3*d, 0), cur+QPoint(10*d, 0))
                p.drawLine(cur+QPoint(0, 3*d), cur+QPoint(0, 10*d))
        box = QRect(min(w-108, max(6, cur.x()-48)), max(40, cur.y()-43), 96, 26)
        p.fillRect(box, QColor(6, 10, 16, 216))
        p.drawText(box, Qt.AlignCenter, label)
        scale = QLinearGradient(16, 0, w-16, 0)
        for i, color in enumerate(COLORS):
            scale.setColorAt(i/(len(COLORS)-1), QColor(color))
        p.fillRect(16, h-40, w-32, 7, scale)
        p.setPen(QColor('#dfeaf0'))
        p.drawText(16, h-12, f'{self.near:g} m')
        p.drawText(QRect(0, h-30, w-16, 24), Qt.AlignRight | Qt.AlignVCenter, f'{self.far:g} m')
        spacing = max(1, math.ceil((self.far-self.near)/6))
        for i in range(1, 8):
            distance = (math.floor(self.near/spacing)+i)*spacing
            t = (distance-self.near)/(self.far-self.near)
            if not .10 < t < .90:
                continue
            p.drawText(QRect(round(16+(w-32)*t)-30, h-30, 60, 24),
                       Qt.AlignCenter, str(distance))


def main():
    """Run the independent viewer until its window or ROS context closes."""
    rclpy.init()
    app = QApplication([])
    node = rclpy.create_node('gemini_depth_view')
    try:
        view = DepthView(node)
        view.show()
        app.exec()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
