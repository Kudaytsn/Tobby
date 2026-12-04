"""speaker: text -> Piper TTS -> Bluetooth headphones.

Subscribes:
  /speech         (std_msgs/String)  normal messages, spoken in order
  /speech/urgent  (std_msgs/String)  safety messages: cut off whatever is
                                     playing, drop the queue, speak now

Audio goes to the system default output. Pair the headphones and make them
the default sink (see README), then `player_cmd` (aplay) plays through them.
Install Piper:  pip install piper-tts  and download a voice .onnx + .onnx.json
"""
import queue
import shlex
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Speaker(Node):

    def __init__(self):
        super().__init__('speaker')
        self.declare_parameter('piper_bin', 'piper')
        self.declare_parameter('piper_model', '/home/ws/voices/en_US-lessac-medium.onnx')
        self.declare_parameter('sample_rate', 22050)  # must match the voice model
        self.declare_parameter('player_cmd', 'aplay -q -r {rate} -f S16_LE -t raw -')

        self.piper_bin = self.get_parameter('piper_bin').value
        self.model = self.get_parameter('piper_model').value
        rate = self.get_parameter('sample_rate').value
        self.player_cmd = shlex.split(self.get_parameter('player_cmd').value.format(rate=rate))

        self.queue = queue.Queue()
        self.lock = threading.Lock()
        self.procs = []  # piper + player processes currently speaking

        self.create_subscription(String, '/speech', self.on_speech, 10)
        self.create_subscription(String, '/speech/urgent', self.on_urgent, 10)

        threading.Thread(target=self._worker, daemon=True).start()
        self.get_logger().info(f'Speaker ready, voice: {self.model}')

    def on_speech(self, msg: String):
        text = msg.data.strip()
        if text and text not in list(self.queue.queue):  # skip duplicates already waiting
            self.queue.put(text)

    def on_urgent(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        with self.queue.mutex:
            self.queue.queue.clear()
        self._stop_current()
        self.queue.put(text)

    def _stop_current(self):
        with self.lock:
            for p in self.procs:
                if p.poll() is None:
                    p.kill()

    def _worker(self):
        while rclpy.ok():
            text = self.queue.get()
            self.get_logger().info(f'Say: "{text}"')
            try:
                self._say(text)
            except (OSError, ValueError) as e:  # missing binary, broken pipe after kill, ...
                self.get_logger().error(f'TTS failed: {e}')

    def _say(self, text: str):
        piper = subprocess.Popen(
            [self.piper_bin, '--model', self.model, '--output-raw'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        player = subprocess.Popen(self.player_cmd, stdin=piper.stdout,
                                  stderr=subprocess.DEVNULL)
        piper.stdout.close()  # player owns the pipe now
        with self.lock:
            self.procs = [piper, player]
        piper.stdin.write(text.encode() + b'\n')
        piper.stdin.close()
        player.wait()
        piper.wait()
        with self.lock:
            self.procs = []

    def destroy_node(self):
        self._stop_current()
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
