"""Synchronized RGB-D admission rules and an optional ROS adapter."""

import math
import threading


def stamp_seconds(stamp):
    if isinstance(stamp, (int, float)):
        value = float(stamp)
    else:
        value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    if not math.isfinite(value):
        raise ValueError('timestamp must be finite')
    return value


class SynchronizedFrameGate:
    """Accept only fresh synchronized pairs after flushing scene-change frames."""

    def __init__(self, sync_slop_sec=0.10, discard_after_change=3):
        self.sync_slop_sec = float(sync_slop_sec)
        self.discard_after_change = int(discard_after_change)
        if not math.isfinite(self.sync_slop_sec) or self.sync_slop_sec < 0.0:
            raise ValueError('sync_slop_sec must be finite and nonnegative')
        if self.discard_after_change < 0:
            raise ValueError('discard_after_change must be nonnegative')
        self._change_stamp = None
        self._remaining = 0
        self.last_rejection_reason = 'SCENE_NOT_INITIALIZED'

    def scene_changed(self, stamp):
        self._change_stamp = stamp_seconds(stamp)
        self._remaining = self.discard_after_change
        self.last_rejection_reason = 'WAITING_FOR_NEW_FRAME'

    def accept(self, rgb_stamp, depth_stamp):
        try:
            rgb_value, depth_value = stamp_seconds(rgb_stamp), stamp_seconds(depth_stamp)
        except ValueError:
            self.last_rejection_reason = 'INVALID_TIMESTAMP'
            return False
        if self._change_stamp is None:
            self.last_rejection_reason = 'SCENE_NOT_INITIALIZED'
            return False
        if rgb_value <= self._change_stamp or depth_value <= self._change_stamp:
            self.last_rejection_reason = 'FRAME_PREDATES_SCENE_CHANGE'
            return False
        if abs(rgb_value - depth_value) > self.sync_slop_sec:
            self.last_rejection_reason = 'SYNC_DELTA_EXCEEDED'
            return False
        if self._remaining:
            self._remaining -= 1
            self.last_rejection_reason = 'DISCARDING_POST_CHANGE_FRAME'
            return False
        self.last_rejection_reason = ''
        return True


class RosSynchronizedCapture:
    """Thin message_filters adapter; importing this module does not require ROS."""

    def __init__(self, node, rgb_topic, depth_topic, queue_size=10, slop_sec=0.10, discard_frames=3):
        try:
            from message_filters import ApproximateTimeSynchronizer, Subscriber
            from sensor_msgs.msg import Image
        except ImportError as exc:
            raise RuntimeError('ROS message_filters and sensor_msgs are required for capture') from exc
        self.gate = SynchronizedFrameGate(slop_sec, discard_frames)
        self._event = threading.Event()
        self._latest = None
        self._rgb = Subscriber(node, Image, rgb_topic)
        self._depth = Subscriber(node, Image, depth_topic)
        self._sync = ApproximateTimeSynchronizer([self._rgb, self._depth], int(queue_size), float(slop_sec))
        self._sync.registerCallback(self._callback)

    def scene_changed(self, stamp):
        self._latest = None
        self._event.clear()
        self.gate.scene_changed(stamp)

    def _callback(self, rgb_message, depth_message):
        if self.gate.accept(rgb_message.header.stamp, depth_message.header.stamp):
            self._latest = (rgb_message, depth_message)
            self._event.set()

    def wait(self, timeout_sec):
        if not self._event.wait(float(timeout_sec)):
            raise TimeoutError(
                'RGB_DEPTH_TIMEOUT: {0}'.format(
                    self.gate.last_rejection_reason
                )
            )

        latest = self._latest
        if latest is None:
            raise TimeoutError(
                'RGB_DEPTH_EMPTY_AFTER_EVENT: {0}'.format(
                    self.gate.last_rejection_reason
                )
            )

        return latest
