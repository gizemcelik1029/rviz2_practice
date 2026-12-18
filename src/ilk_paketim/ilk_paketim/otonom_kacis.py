import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

# /odom yaklaşık 50 Hz yayınlanıyor: 150 mesaj ≈ 3 saniye
SIKISMA_ESIGI = 150


class OtonomKacis(Node):
    def __init__(self):
        super().__init__('otonom_kacis')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/lidar', self.lidar_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.donus_yonu = 0
        self.geri_sayac = 0
        self.referans_x = None
        self.referans_y = None
        self.hareketsiz_sayac = 0
        self.son_lineer = 0.0
        self.get_logger().info('Kapalı Arena Otonom Sürüş Başlatıldı!')

    def yayinla(self, hiz):
        self.son_lineer = hiz.linear.x
        self.cmd_pub.publish(hiz)

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.referans_x is None:
            self.referans_x, self.referans_y = x, y
            return

        # Sadece robot ileri gitmeye çalışırken sıkışma say (yerinde dönmek sıkışma değildir)
        ileri_gidiyor = abs(self.son_lineer) > 0.05
        if self.geri_sayac == 0 and ileri_gidiyor:
            if math.hypot(x - self.referans_x, y - self.referans_y) < 0.15:
                self.hareketsiz_sayac += 1
            else:
                self.hareketsiz_sayac = 0
                self.referans_x, self.referans_y = x, y
        else:
            self.referans_x, self.referans_y = x, y
            self.hareketsiz_sayac = 0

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

        # 360 örnekli tarama: indeks 180 tam ön
        sag_on = self.bolge_min_mesafe(msg.ranges, 90, 155, msg.range_min, msg.range_max)
        tam_on = self.bolge_min_mesafe(msg.ranges, 155, 205, msg.range_min, msg.range_max)
        sol_on = self.bolge_min_mesafe(msg.ranges, 205, 270, msg.range_min, msg.range_max)

        hiz = Twist()

        # 0. Sıkışma tespiti
        if self.hareketsiz_sayac > SIKISMA_ESIGI and self.geri_sayac == 0:
            self.hareketsiz_sayac = 0
            self.donus_yonu = -1 if self.donus_yonu == 1 else 1
            self.geri_sayac = 15
            self.get_logger().info('Sıkışma algılandı, geri çıkılıyor...')

        # 1. Aktif geri manevra
        if self.geri_sayac > 0:
            self.geri_sayac -= 1
            hiz.linear.x = -0.35
            hiz.angular.z = 0.9 * self.donus_yonu
            self.yayinla(hiz)
            return

        # 2. Çok yakın engel -> geri manevra başlat
        if tam_on < 0.45 or sag_on < 0.35 or sol_on < 0.35:
            if self.donus_yonu == 0:
                self.donus_yonu = 1 if sol_on >= sag_on else -1
            self.geri_sayac = 12
            hiz.linear.x = -0.35
            hiz.angular.z = 0.9 * self.donus_yonu

        # 3. Duvar / kutu yaklaştı -> çarpmadan yön değiştir
        elif tam_on < 0.95 or sag_on < 0.65 or sol_on < 0.65:
            if self.donus_yonu == 0:
                self.donus_yonu = 1 if sol_on >= sag_on else -1
            hiz.linear.x = 0.0
            hiz.angular.z = 1.0 * self.donus_yonu

        # 4. Önü açık -> ilerle
        elif tam_on > 1.1 and sag_on > 0.75 and sol_on > 0.75:
            self.donus_yonu = 0
            hiz.linear.x = 0.45
            hiz.angular.z = 0.0

        else:
            if self.donus_yonu != 0:
                hiz.linear.x = 0.0
                hiz.angular.z = 1.0 * self.donus_yonu
            else:
                hiz.linear.x = 0.4
                hiz.angular.z = 0.0

        self.yayinla(hiz)


def main(args=None):
    rclpy.init(args=args)
    dugum = OtonomKacis()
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