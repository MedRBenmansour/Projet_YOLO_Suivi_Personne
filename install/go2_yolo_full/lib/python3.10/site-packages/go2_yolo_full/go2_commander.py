import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
import json
import subprocess
import time
import os

from gtts import gTTS

# ✅ PARAMÈTRES
CENTER_TOL = 80
MAX_TURN   = 0.2
STOP_AREA  = 0.4


class Go2Commander(Node):
    def __init__(self):
        super().__init__('go2_commander')

        self.sub = self.create_subscription(
            String,
            '/detections',
            self.callback,
            10
        )

        self.sport = SportClient()
        self.sport.SetTimeout(10.0)
        self.sport.Init()

        # ✅ robot debout
        self.get_logger().info("🟢 Robot se lève...")
        self.sport.StandUp()
        time.sleep(2)

        self.last_label = None
        self.last_detection_time = self.get_clock().now()

        # ✅ AUDIO
        self.has_spoken = False

        self.get_logger().info('✅ Commander prêt')

    # ✅ VOIX gTTS
    def speak(self):
        try:
            tts = gTTS(
                text="Bonjour ! Je te vois, je vais vous accompagner",
                lang='fr'
            )
            tts.save("voice.mp3")

            os.system("mpg123 voice.mp3")

            os.remove("voice.mp3")

        except Exception as e:
            self.get_logger().warn(f"❌ Audio error: {e}")

    # ✅ bip léger
    def beep(self):
        try:
            subprocess.Popen([
                'paplay',
                '/usr/share/sounds/freedesktop/stereo/complete.oga'
            ])
        except Exception:
            pass

    def callback(self, msg):
        try:
            detections = json.loads(msg.data)
        except Exception:
            self.get_logger().warn("❌ JSON invalide → STOP")
            self.sport.StopMove()
            return

        # ✅ PERSON ONLY
        persons = [d for d in detections if d['label'] == 'person']

        if not persons:
            now = self.get_clock().now()
            dt = (now - self.last_detection_time).nanoseconds / 1e9

            if dt > 1.0:
                self.get_logger().info("👀 Personne perdue → STOP")
                self.sport.StopMove()
            else:
                self.get_logger().info("⏳ Perte courte → continue")

            return

        # ✅ meilleure personne
        best = max(persons, key=lambda d: d['rel_area'])

        self.last_detection_time = self.get_clock().now()

        cx       = best['centroid'][0]
        rel_area = best['rel_area']
        img_w    = best['img_w']

        # ✅ AUDIO UNE SEULE FOIS
        if not self.has_spoken:
            self.speak()
            self.has_spoken = True

        # ✅ petite notification
        if self.last_label != "person":
            self.beep()
            self.last_label = "person"

        # ✅ gestion distance intelligente
        if rel_area > STOP_AREA:
            self.get_logger().info("🛑 Trop proche → STOP")
            self.sport.StopMove()
            return
        elif rel_area > 0.25:
            speed = 0.1
        elif rel_area > 0.1:
            speed = 0.18
        else:
            speed = 0.3

        # ✅ direction
        erreur = cx - img_w // 2
        turn = erreur / img_w
        turn = max(min(turn, MAX_TURN), -MAX_TURN)

        # ✅ logs
        if abs(erreur) < CENTER_TOL:
            self.get_logger().info(f'➡️ PERSONNE CENTRÉE → AVANCE ({speed:.2f})')
        else:
            self.get_logger().info(f'↪️ SUIVI PERSONNE → turn={turn:.2f}')

        # ✅ mouvement fluide
        self.sport.Move(speed, 0.0, -turn)


def main():
    ChannelFactoryInitialize(0, "enxcc96e5a6ee50")

    rclpy.init()

    node = Go2Commander()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.get_logger().info('🛑 Arrêt du node')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

