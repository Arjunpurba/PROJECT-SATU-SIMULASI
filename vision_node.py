#!/usr/bin/env python3
import cv2, math, os, time, numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker, MarkerArray


def get_bbox(mask, min_area=60):
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = [cv2.boundingRect(c) for c in cnts if cv2.contourArea(c) >= min_area]
    return max(boxes, key=lambda b: (b[1] + b[3], b[2] * b[3])) if boxes else None


def get_blocks(mask, min_area=300, img_shape=None, border_margin=10):
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blocks = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        # Jika objek terpotong di tepi frame kamera, jangan anggap sebagai box valid
        if img_shape is not None:
            ih, iw = img_shape[:2]
            if x <= border_margin or y <= border_margin or (x + w) >= (iw - border_margin) or (y + h) >= (ih - border_margin):
                continue

        peri = cv2.arcLength(c, True)
        if peri <= 0:
            continue

        # 1. Tolak bentuk lingkaran (bola memiliki circularity tinggi > 0.78)
        circ = 4.0 * math.pi * area / (peri * peri)
        if circ > 0.78:
            continue

        # 2. Periksa orientasi persegi minimum (minAreaRect)
        rect = cv2.minAreaRect(c)
        rw, rh = rect[1]
        if rw <= 0 or rh <= 0:
            continue
        rect_area = rw * rh
        rect_fullness = area / rect_area
        # Balok/box memiliki kepadatan persegi tinggi (>= 0.86), bola lingkaran maks pi/4 = 0.785
        if rect_fullness < 0.86:
            continue

        # 3. Box harus memiliki tepat 4 sudut konveks
        approx = cv2.approxPolyDP(c, 0.035 * peri, True)
        if len(approx) != 4 or not cv2.isContourConvex(approx):
            continue

        # 4. Keempat sudut interior harus mendekati siku-siku (65 - 115 derajat)
        pts = approx.reshape(4, 2)
        valid_angles = True
        for i in range(4):
            p0, p1, p2 = pts[(i - 1) % 4], pts[i], pts[(i + 1) % 4]
            v1, v2 = p0 - p1, p2 - p1
            cos_a = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-6)
            ang = np.degrees(np.arccos(np.clip(cos_a, -1.0, 1.0)))
            if not (65.0 <= ang <= 115.0):
                valid_angles = False
                break
        if not valid_angles:
            continue

        blocks.append((c, (x, y, w, h)))
    return blocks


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        for name, val in [('camera_hfov', 1.3962634), ('ball_radius', 0.04),
                          ('map_frame', 'odom'), ('camera_frame', 'camera_link'),
                          ('marker_lifetime', 0.5), ('capture_dir', 'captures'),
                          ('capture_min_frames', 3), ('block_min_area', 400.0)]:
            self.declare_parameter(name, val)

        self.hfov = float(self.get_parameter('camera_hfov').value)
        self.ball_radius = float(self.get_parameter('ball_radius').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.camera_frame = str(self.get_parameter('camera_frame').value)
        self.marker_lifetime = float(self.get_parameter('marker_lifetime').value)
        self.capture_dir = str(self.get_parameter('capture_dir').value)
        self.capture_min_frames = int(self.get_parameter('capture_min_frames').value)
        self.block_min_area = float(self.get_parameter('block_min_area').value)

        os.makedirs(self.capture_dir, exist_ok=True)
        self.block_hits = {'blue': 0, 'green': 0}
        self.captured = {'blue': False, 'green': False}

        self.create_subscription(Image, '/camera/image_raw', self.callback, 10)
        self.bbox_pub = self.create_publisher(PointStamped, '/vision/bbox_center', 10)
        self.det_pub = self.create_publisher(Bool, '/vision/detected', 10)
        self.img_pub = self.create_publisher(Image, '/vision/image_debug', 10)
        self.red_pub = self.create_publisher(PointStamped, '/vision/red_ball_position', 10)
        self.green_pub = self.create_publisher(PointStamped, '/vision/green_ball_position', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/vision/ball_markers', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.kernel = np.ones((3, 3), np.uint8)

    def estimate_position(self, box, w, h):
        x, y, bw, bh = box
        fx = (w / 2.0) / math.tan(self.hfov / 2.0)
        z = fx * self.ball_radius / max((bw + bh) / 4.0, 1.0)
        pt = PointStamped()
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.header.frame_id = self.camera_frame
        pt.point.x = z
        pt.point.y = -((x + bw / 2.0) - w / 2.0) * z / fx
        pt.point.z = -((y + bh / 2.0) - h / 2.0) * z / fx
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.camera_frame, Time())
            res = do_transform_point(pt, tf)
            res.header.stamp = pt.header.stamp
            return res
        except Exception:
            return None

    def make_marker(self, m_id, pt, rgb, text=None):
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id, m.ns, m.id = self.map_frame, 'detected_balls', m_id
        m.action, m.lifetime = Marker.ADD, Duration(seconds=self.marker_lifetime).to_msg()
        m.pose.position = pt.point
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1.0
        if text:
            m.type = Marker.TEXT_VIEW_FACING
            m.pose.position.z += self.ball_radius + 0.05
            m.scale.z, m.text = 0.08, text
        else:
            m.type = Marker.SPHERE
            m.scale.x = m.scale.y = m.scale.z = 2.0 * self.ball_radius
        return m

    def capture_block(self, img, box, color):
        # Hanya tangkap dan simpan box berwarna biru dan hijau
        if color not in ('blue', 'green'):
            return False
        if self.captured[color] or not box:
            return False
        self.block_hits[color] += 1
        if self.block_hits[color] < self.capture_min_frames:
            return False
        x, y, bw, bh = box
        crop = img[max(0, y-8):min(img.shape[0], y+bh+8), max(0, x-8):min(img.shape[1], x+bw+8)]
        if crop.size > 0:
            path = os.path.join(self.capture_dir, f'{color}_block_{int(time.time()*1000)}.jpg')
            cv2.imwrite(path, crop)
            self.captured[color] = True
            self.get_logger().info(f'Captured {color.upper()} BOX -> {path}')
            return True
        return False

    def callback(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding in ('rgb8', 'RGB8'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

        h, w = img.shape[:2]
        debug = img.copy()
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        red = cv2.morphologyEx(
            cv2.inRange(hsv, (0, 130, 60), (8, 255, 255)) |
            cv2.inRange(hsv, (172, 130, 60), (180, 255, 255)),
            cv2.MORPH_OPEN, self.kernel)
        green = cv2.morphologyEx(cv2.inRange(hsv, (35, 70, 50), (85, 255, 255)), cv2.MORPH_OPEN, self.kernel)
        blue = cv2.morphologyEx(cv2.inRange(hsv, (95, 80, 40), (140, 255, 255)), cv2.MORPH_OPEN, self.kernel)

        g_blocks = get_blocks(green, self.block_min_area, img_shape=(h, w))
        b_blocks = get_blocks(blue, self.block_min_area, img_shape=(h, w))

        g_balls = green.copy()
        for c, _ in g_blocks:
            cv2.drawContours(g_balls, [c], -1, 0, -1)

        r_box, g_box = get_bbox(red), get_bbox(g_balls)
        detected = (r_box is not None and g_box is not None)

        # Publish 3D ball markers
        markers = MarkerArray()
        for name, box, pub, rgb, m_id in [('Red', r_box, self.red_pub, (1.0, 0.1, 0.1), 0),
                                          ('Green', g_box, self.green_pub, (0.1, 0.8, 0.1), 1)]:
            if box:
                pt = self.estimate_position(box, w, h)
                if pt:
                    pub.publish(pt)
                    markers.markers += [self.make_marker(m_id, pt, rgb),
                                        self.make_marker(m_id + 10, pt, rgb, name.upper())]
        if markers.markers:
            self.marker_pub.publish(markers)

        # Block detection & one-time capture
        status = []
        for col, blks, col_bgr in [('blue', b_blocks, (255, 0, 0)), ('green', g_blocks, (0, 255, 0))]:
            for _, (bx, by, bw, bh) in blks:
                cv2.rectangle(debug, (bx, by), (bx + bw, by + bh), col_bgr, 2)
                cv2.putText(debug, f'{col.upper()} BLOCK', (bx, max(by - 5, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, col_bgr, 2)
            self.capture_block(img, blks[0][1] if blks else None, col)
            if self.captured[col]:
                status.append(f'{col.upper()} CAPTURED')
                if blks:
                    bx, by, bw, bh = blks[0][1]
                    cv2.putText(debug, 'CAPTURED', (bx, min(by + bh + 16, h - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, col_bgr, 2)
            elif blks:
                status.append(f'{col.upper()} BLOCK')

        # Steering guidance towards midpoint of red and green balls
        if detected:
            centers = [(b[0] + b[2] // 2, b[1] + b[3] // 2) for b in (r_box, g_box)]
            mx = (centers[0][0] + centers[1][0]) // 2
            ang = -math.atan2(mx - w / 2, (w / 2) / math.tan(0.6981))

            pt = PointStamped()
            pt.header, pt.point.x, pt.point.z = msg.header, ang, (mx - w / 2) / (w / 2)
            self.bbox_pub.publish(pt)

            for (bx, by, bw, bh), c_bgr, ctr in zip((r_box, g_box), ((0, 0, 255), (0, 255, 0)), centers):
                cv2.rectangle(debug, (bx, by), (bx + bw, by + bh), c_bgr, 2)
                cv2.circle(debug, ctr, 4, c_bgr, -1)
            bar_text, bar_color = f'CENTER ERROR: {math.degrees(ang):+.1f} deg', (0, 150, 0)
        else:
            bar_text, bar_color = 'SEARCHING RED & GREEN...', (0, 100, 220)

        self.det_pub.publish(Bool(data=detected))
        cv2.rectangle(debug, (10, 10), (w - 10, 45), bar_color, -1)
        cv2.putText(debug, bar_text, (20, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if status:
            cv2.putText(debug, ' | '.join(status), (20, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)

        out = Image()
        out.header, out.height, out.width = msg.header, h, w
        out.encoding, out.step, out.data = 'bgr8', w * 3, debug.tobytes()
        self.img_pub.publish(out)

        cv2.imshow('Robot Vision', debug)
        cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
