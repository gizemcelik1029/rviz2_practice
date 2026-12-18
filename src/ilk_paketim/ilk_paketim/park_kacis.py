import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

SIKISMA_SURESI = 3.0   # saniye: ileri gitmeye çalışıp 0.25 m ilerleyemezse sıkışmış say
ACIK_ONAY = 5          # dönüşten sonra ilerlemeden önce kaç ardışık "yol açık" lidar mesajı beklenir


class ParkKacis(Node):
    def __init__(self):
        super().__init__('park_kacis')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/lidar', self.lidar_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.donus_yonu = 0
        self.geri_sayac = 0
        self.u_donus_sayaci = 0
        self.duz_gitme_sayaci = 0
        self.referans_x = None
        self.referans_y = None
        self.takildi_zaman = None
        self.acik_sayac = 0
        self.son_lineer = 0.0
        self.get_logger().info('Oyun Parkı Otonom Sürüş Başlatıldı!')

    def yayinla(self, hiz):
        self.son_lineer = hiz.linear.x
        self.cmd_pub.publish(hiz)

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.referans_x is None:
            self.referans_x, self.referans_y = x, y
            return

        # Sadece belirgin şekilde ileri gitmeye çalışırken sıkışma say
        ileri_gidiyor = abs(self.son_lineer) > 0.3
        if self.geri_sayac == 0 and ileri_gidiyor:
            if math.hypot(x - self.referans_x, y - self.referans_y) < 0.25:
                if self.takildi_zaman is None:
                    self.takildi_zaman = time.monotonic()
            else:
                self.takildi_zaman = None
                self.referans_x, self.referans_y = x, y
        else:
            self.takildi_zaman = None
            self.referans_x, self.referans_y = x, y

    def bolge_min_mesafe(self, ranges, baslangic, bitis, r_min, r_max):
        dilim = ranges[baslangic:bitis]
        gecerli = []
        for m in dilim:
            if m == float('-inf'):
                gecerli.append(r_min)      # menzil altı okuma: engel çok yakın
            elif r_min < m < r_max:
                gecerli.append(m)
        return min(gecerli) if gecerli else 10.0

    def lidar_callback(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return

        sag_on = self.bolge_min_mesafe(msg.ranges, n // 8, (n // 2) - 40, msg.range_min, msg.range_max)
        tam_on = self.bolge_min_mesafe(msg.ranges, (n // 2) - 40, (n // 2) + 40, msg.range_min, msg.range_max)
        sol_on = self.bolge_min_mesafe(msg.ranges, (n // 2) + 40, (7 * n) // 8, msg.range_min, msg.range_max)

        yol_acik = tam_on > 2.6 and sag_on > 1.7 and sol_on > 1.7
        self.acik_sayac = self.acik_sayac + 1 if yol_acik else 0

        # Teşhis satırı: sorun çözülünce silebilirsin
        self.get_logger().info(
            f'sag={sag_on:.2f} on={tam_on:.2f} sol={sol_on:.2f} yon={self.donus_yonu} acik={self.acik_sayac}',
            throttle_duration_sec=0.5)

        hiz = Twist()

        if (self.takildi_zaman is not None and self.geri_sayac == 0
                and time.monotonic() - self.takildi_zaman > SIKISMA_SURESI):
            self.takildi_zaman = None
            self.u_donus_sayaci = 0
            self.duz_gitme_sayaci = 0
            self.donus_yonu = -1 if self.donus_yonu == 1 else 1
            self.geri_sayac = 25
            self.get_logger().info('Sıkışma algılandı, geri çıkılıyor...')

        if self.geri_sayac > 0:
            self.geri_sayac -= 1
            self.duz_gitme_sayaci = 0
            hiz.linear.x = -0.6
            hiz.angular.z = 0.8 * self.donus_yonu
            self.yayinla(hiz)
            return

        if self.u_donus_sayaci > 0:
            self.u_donus_sayaci -= 1
            hiz.linear.x = -0.15
            hiz.angular.z = 1.0
            self.yayinla(hiz)
            return

        if tam_on < 1.3 or sag_on < 1.0 or sol_on < 1.0:
            if self.donus_yonu == 0:
                self.donus_yonu = 1 if sol_on >= sag_on else -1
            self.geri_sayac = 18
            self.duz_gitme_sayaci = 0
            hiz.linear.x = -0.55
            hiz.angular.z = 0.9 * self.donus_yonu
        elif tam_on < 2.4 or sag_on < 1.6 or sol_on < 1.6:
            if self.donus_yonu == 0:
                self.donus_yonu = 1 if sol_on >= sag_on else -1
            self.duz_gitme_sayaci = 0
            hiz.linear.x = 0.0
            hiz.angular.z = 1.0 * self.donus_yonu
        elif yol_acik and (self.donus_yonu == 0 or self.acik_sayac >= ACIK_ONAY):
            self.duz_gitme_sayaci += 1
            if self.duz_gitme_sayaci > 60:
                self.duz_gitme_sayaci = 0
                self.u_donus_sayaci = 30
                hiz.linear.x = -0.15
                hiz.angular.z = 1.0
            else:
                self.donus_yonu = 0
                hiz.linear.x = 0.7
                hiz.angular.z = 0.0
        else:
            if self.donus_yonu != 0:
                hiz.linear.x = 0.0
                hiz.angular.z = 1.0 * self.donus_yonu
            else:
                hiz.linear.x = 0.6
                hiz.angular.z = 0.0

        self.yayinla(hiz)


def main(args=None):
    rclpy.init(args=args)
    dugum = ParkKacis()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            dugum.cmd_pub.publish(Twist())
            dugum.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()