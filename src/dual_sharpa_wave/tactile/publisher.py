"""Publish legacy topics and atomic frames from one bounded cache."""

from sensor_msgs.msg import Image


class TactilePublisher:
    def __init__(self, node, backend, tactile_frame_type, warn):
        self.node = node
        self._backend = backend
        self._warn = warn
        self._tactile_formats = {}
        from dual_sharpa_wave.tactile.cache import BLOCKS, FINGERS
        from std_msgs.msg import Float64MultiArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._tactile_publishers = {
            (finger, block): node.create_publisher(
                Image, f'tactile/{finger}/{block.lower()}', qos)
            for finger in FINGERS for block in BLOCKS
        }
        self._f6_publishers = {
            finger: node.create_publisher(Float64MultiArray, f'tactile/{finger}/f6', qos)
            for finger in FINGERS
        }
        self._frame_publishers = {
            finger: node.create_publisher(
                tactile_frame_type, f'tactile/{finger}/frame', qos)
            for finger in FINGERS
        }

    def publish(self):
        from dual_sharpa_wave.tactile.cache import FINGERS, to_image
        from dual_sharpa_wave.tactile.contract import to_frame_message
        from std_msgs.msg import Float64MultiArray
        frames, error = self._backend.take_tactile_frames()
        if error:
            self._warn('tactile_receive', f'Tactile receive error: {error}')
        for frame in frames:
            finger = FINGERS[frame.channel % 5]
            signature = tuple((key, value.shape, str(value.dtype))
                              for key, value in frame.blocks.items())
            if self._tactile_formats.get(frame.channel) != signature:
                self._tactile_formats[frame.channel] = signature
                self.node.get_logger().info(
                    f'Tactile ch={frame.channel} {finger} sdk_ts={frame.sdk_ts} '
                    f'frame_id={frame.frame_id} blocks={signature}')
            for block, error in frame.errors.items():
                self._warn(f'tactile_{frame.channel}_{block}', f'{finger}/{block}: {error}')
            for block, array in frame.blocks.items():
                publisher = self._tactile_publishers[finger, block]
                if publisher.get_subscription_count():
                    publisher.publish(to_image(array, frame.stamp))
            if frame.f6 is not None and self._f6_publishers[finger].get_subscription_count():
                self._f6_publishers[finger].publish(Float64MultiArray(data=frame.f6.tolist()))
            if self._frame_publishers[finger].get_subscription_count():
                self._frame_publishers[finger].publish(to_frame_message(
                    frame, lambda: self.node.get_clock().now().to_msg()))
