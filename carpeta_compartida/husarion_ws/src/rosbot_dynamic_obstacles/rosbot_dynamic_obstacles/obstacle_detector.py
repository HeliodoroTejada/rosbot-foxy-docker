
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')

        # Parametros del algoritmo
        self.declare_parameter('cluster_distance', 0.15)
        self.declare_parameter('min_cluster_points', 3)

        self.cluster_distance = self.get_parameter(
            'cluster_distance').value

        self.min_cluster_points = self.get_parameter(
            'min_cluster_points').value

        # Suscripcion al LiDAR
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Publicacion de centroides para RViz
        self.marker_pub = self.create_publisher(
            Marker,
            '/dynamic_obstacles/centroids',
            10
        )

        self.get_logger().info('Obstacle detector iniciado')

    def scan_callback(self, msg):

        clusters = []
        current_cluster = []

        for i, distance in enumerate(msg.ranges):

            # Descartar medidas invalidas
            if (not math.isfinite(distance)
                    or distance < msg.range_min
                    or distance > msg.range_max):

                if current_cluster:
                    clusters.append(current_cluster)
                    current_cluster = []

                continue

            # Conversion de coordenadas polares a cartesianas
            angle = msg.angle_min + i * msg.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            point = (x, y)

            if current_cluster:

                previous = current_cluster[-1]

                separation = math.hypot(
                    x - previous[0],
                    y - previous[1]
                )

                # Si los puntos estan separados,
                # comenzamos un nuevo grupo
                if separation > self.cluster_distance:
                    clusters.append(current_cluster)
                    current_cluster = []

            current_cluster.append(point)

        if current_cluster:
            clusters.append(current_cluster)

        # Calculo de los centroides
        centroids = []

        for cluster in clusters:

            if len(cluster) < self.min_cluster_points:
                continue

            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)

            centroids.append((cx, cy))

        self.publish_centroids(msg, centroids)

    def publish_centroids(self, scan, centroids):

        marker = Marker()

        marker.header = scan.header
        marker.ns = 'obstacle_centroids'
        marker.id = 0

        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.12
        marker.scale.y = 0.12
        marker.scale.z = 0.12

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        for cx, cy in centroids:

            point = Point()
            point.x = cx
            point.y = cy
            point.z = 0.0

            marker.points.append(point)

        self.marker_pub.publish(marker)


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
