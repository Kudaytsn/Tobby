"""speaker: text -> Piper TTS -> robot speaker (Bluetooth headphones later).

Subscribes:
  /speech         (std_msgs/String)  normal messages, spoken in order
  /speech/urgent  (std_msgs/String)  safety messages: cut off whatever is
                                     playing, drop the queue, speak now
  /speech/low     (std_msgs/String)  only if nothing is playing or waiting,
                                     otherwise dropped (obstacle chatter must
                                     never cut off or delay sign reading)

Fixed phrases (`preload_phrases`) are made at startup and saved in
`cache_dir`, so they play instantly; other text is streamed and then cached.
The phrases must match what the other nodes publish EXACTLY.
Settings: src/guide_dog_bringup/config/speaker.yaml
"""
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .tts import Voice

DEFAULT_PHRASES = [
    # pace_control
    'Stop. Obstacle ahead.', 'Paused.', 'Resuming.',
    'Pace: slow.', 'Pace: normal.', 'Pace: fast.',
    'Obstacle ahead. Going left.', 'Obstacle ahead. Going right.',
    # guide_nav
    'Almost there.', 'Stopped.', 'Trip cancelled.', 'Navigation is not ready yet.',
    # guide_nav route (route_node.py, avoid.py)
    'Route ready.', 'Starting the route.', 'We have arrived.', 'I am off the route. Stopping.',
    'I lost my position. Waiting.', 'I do not know where I am yet.',
    'Be careful, obstacle ahead.', 'Someone walking by.', 'Going around.',
    'Back at start. Press A to go.',
    'Please check my start position, then press B.',
    'Handle released. Stopping.', 'Hold the trigger to walk.', "Let's go.",
    # sign_reader
    'Looking for signs.', 'I could not find any readable signs.', 'Done looking.',
    'Sign reading is not available.',
    'Stop sign ahead.', 'Stop sign on your left.', 'Stop sign on your right.',
] + [f'Traffic light {where}. {look} Please check before crossing.'
     for where in ('ahead', 'on your left', 'on your right')
     for look in ('It looks red.', 'It looks green.', 'I cannot tell its colour.')]


class Speaker(Node):

    def __init__(self):
        super().__init__('speaker')
        self.declare_parameter('piper_bin', '/home/ws/piper/piper')
        self.declare_parameter('piper_model', '/home/ws/voices/en_US-lessac-medium.onnx')
        self.declare_parameter('sample_rate', 22050)  # must match the voice model
        self.declare_parameter('player_cmd', 'aplay -q -r {rate} -f S16_LE -t raw -')
        self.declare_parameter('volume_gain', 1.0)    # 1.0 = as Piper makes it (tested best)
        self.declare_parameter('cache_dir', '~/.cache/doggy_tts')
        self.declare_parameter('preload_phrases', DEFAULT_PHRASES)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.voice = Voice(g('piper_bin'), g('piper_model'), g('sample_rate'),
                           g('player_cmd'), g('volume_gain'), g('cache_dir'),
                           log=self.get_logger().info)
        self.queue = queue.Queue()

        self.create_subscription(String, '/speech', self.on_speech, 10)
        self.create_subscription(String, '/speech/urgent', self.on_urgent, 10)
        self.create_subscription(String, '/speech/low', self.on_low, 10)
        self.busy = False

        threading.Thread(target=self._preload, args=(list(g('preload_phrases')),),
                         daemon=True).start()
        threading.Thread(target=self._worker, daemon=True).start()
        self.get_logger().info(f'Speaker ready, voice: {g("piper_model")}')

    def _preload(self, phrases):
        try:
            made = self.voice.preload(phrases)
            self.get_logger().info(f'Phrases ready: {len(phrases)} ({made} newly made)')
        except OSError as e:
            self.get_logger().error(f'Preloading failed: {e}')

    def on_speech(self, msg: String):
        text = msg.data.strip()
        if text and text not in list(self.queue.queue):  # skip duplicates already waiting
            self.queue.put(text)

    def on_low(self, msg: String):
        text = msg.data.strip()
        if text and not self.busy and self.queue.empty():
            self.queue.put(text)

    def on_urgent(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        with self.queue.mutex:
            self.queue.queue.clear()
        self.voice.stop()
        self.queue.put(text)

    def _worker(self):
        while rclpy.ok():
            text = self.queue.get()
            self.busy = True
            try:
                info = self.voice.say(text)
                self.get_logger().info(
                    f'Said ({info["source"]}, started after {info["first_audio_s"] or 0:.2f} s): "{text}"')
            except OSError as e:  # missing piper / aplay
                self.get_logger().error(f'TTS failed: {e}')
            finally:
                self.busy = not self.queue.empty()

    def destroy_node(self):
        self.voice.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Speaker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
