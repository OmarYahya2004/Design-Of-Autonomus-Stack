import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDrive
from sensor_msgs.msg import Image
from ultralytics import YOLO

# Pretrained COCO class IDs
PEDESTRIAN_CLASSES = {0}  # person
OBSTACLE_CLASSES = {
    1,   # bicycle
    2,   # car
    3,   # motorcycle
    5,   # bus
    7,   # truck
    10,  # fire hydrant
    11,  # stop sign
    13,  # bench
    28,  # suitcase
    56,  # chair
    58,  # potted plant
}


class YoloSafetyNode(Node):
    def __init__(self):
        super().__init__('yolo_safety_node')

        # Parameters
        self.model_name = self.declare_parameter('model', 'yolov8n.pt').value
        self.conf_thresh = self.declare_parameter('confidence', 0.25).value
        # Fraction of image height that triggers stop / avoid
        self.ped_slow_h = self.declare_parameter('pedestrian_slow_height_ratio', 0.12).value
        self.ped_stop_h = self.declare_parameter('pedestrian_stop_height_ratio', 0.65).value
        self.obs_avoid_h = self.declare_parameter('obstacle_avoid_height_ratio', 0.32).value
        self.obs_stop_h = self.declare_parameter('obstacle_stop_height_ratio', 0.50).value
        # Forward danger corridor (horizontal fraction of frame)
        self.corridor_min_x = self.declare_parameter('corridor_min_x', 0.25).value
        self.corridor_max_x = self.declare_parameter('corridor_max_x', 0.75).value

        self.get_logger().info(f'Loading pretrained YOLO model: {self.model_name}')
        self.model = YOLO(self.model_name)

        # Latest teleop command from user
        self.teleop_cmd = AckermannDrive()
        self.override_active = False
        self.override_cmd = AckermannDrive()
        self.status_text = 'SAFE - TELEOP'
        self.last_danger_time = 0.0

        # Subscriptions
        self.create_subscription(
            AckermannDrive, '/Car_Ackrm_Teleop', self.teleop_callback, 10
        )
        self.create_subscription(
            Image, '/front_camera/image_raw', self.image_callback, 1
        )

        # Publishers
        self.cmd_pub = self.create_publisher(AckermannDrive, '/Car_Ackrm', 10)
        self.img_pub = self.create_publisher(Image, '/yolo/annotated_image', 10)

        # Publish commands at 20 Hz so Webots always gets fresh overrides
        self.create_timer(0.05, self.publish_active_command)

    def teleop_callback(self, msg: AckermannDrive):
        self.teleop_cmd = msg
        if not self.override_active:
            self.cmd_pub.publish(self.teleop_cmd)

    def publish_active_command(self):
        if self.override_active:
            self.cmd_pub.publish(self.override_cmd)
        else:
            self.cmd_pub.publish(self.teleop_cmd)

    def image_callback(self, msg: Image):
        # Convert ROS Image (bgra8 from Webots) to BGR numpy array
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            (msg.height, msg.width, 4)
        )
        bgr = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        h, w = bgr.shape[:2]

        results = self.model.predict(bgr, conf=self.conf_thresh, verbose=False)[0]

        danger_level = 0  # 0=safe, 1=avoid obstacle, 2=emergency stop
        avoid_steer = 0.0
        reason = 'SAFE - TELEOP'

        # Draw forward danger corridor
        c_left = int(w * self.corridor_min_x)
        c_right = int(w * self.corridor_max_x)
        cv2.line(bgr, (c_left, 0), (c_left, h), (255, 255, 0), 1)
        cv2.line(bgr, (c_right, 0), (c_right, h), (255, 255, 0), 1)
        
        # Trigger earlier at higher speeds (e.g., at 9 m/s, threshold drops to ~0.11)
        #speed = max(0.0, self.teleop_cmd.speed)
        #effective_ped_stop_h = max(0.22, self.ped_stop_h - 0.005 * speed)
        
        for box in results.boxes:
            cls_id = int(box.cls[0])
            conf = float(box.conf[0])
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            label = self.model.names[cls_id]

            cx = (x1 + x2) / 2.0
            box_h_ratio = (y2 - y1) / float(h)
            in_corridor = (c_left <= cx <= c_right)

            color = (0, 255, 0)  # Green by default

            if cls_id in PEDESTRIAN_CLASSES and in_corridor:
             if box_h_ratio >= self.ped_stop_h:
                 danger_level = 2
                 reason = f'STOP: PEDESTRIAN ({conf:.2f})'
                 color = (0, 0, 255)  # Red
             elif box_h_ratio >= self.ped_slow_h and danger_level < 2:
                 danger_level = 3
                 reason = f'SLOW: PEDESTRIAN AHEAD ({conf:.2f})'
                 color = (0, 165, 255)  # Orange

            elif cls_id in OBSTACLE_CLASSES and in_corridor:
                if box_h_ratio >= self.obs_stop_h:
                    danger_level = 2
                    reason = f'STOP: {label.upper()} ({conf:.2f})'
                    color = (0, 0, 255)
                elif box_h_ratio >= self.obs_avoid_h and danger_level < 2:
                    danger_level = 1
                    # Webots convention: + = RIGHT, - = LEFT
                    avoid_steer = 0.35 if cx < (w / 2.0) else -0.35
                    direction = 'RIGHT' if avoid_steer > 0 else 'LEFT'
                    reason = f'AVOID {label.upper()} -> {direction}'
                    color = (0, 165, 255)  # Orange

            cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
            cv2.putText(
                bgr,
                f'{label} {conf:.2f} (h:{box_h_ratio:.2f})',
                (x1, max(15, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                2,
            )

        # YOLO drops the pedestrian for a frame or two when they get close (body cut off
        # by the image edge). Without this, a single missed frame hands control back to
        # teleop, which at high speed means full throttle into the pedestrian.
        # So keep the last override until nothing has been seen for 1 s.
        now = self.get_clock().now().nanoseconds * 1e-9
        if danger_level != 0:
            self.last_danger_time = now
        hold = (danger_level == 0 and self.override_active
                and now - self.last_danger_time < 1.0)

        # Apply decision logic
        if hold:
            pass  # keep previous override_cmd
        elif danger_level == 2 and self.teleop_cmd.speed > 0.0:
            self.override_active = True
            self.override_cmd = AckermannDrive(speed=0.0, steering_angle=0.0)
        elif danger_level == 3 and self.teleop_cmd.speed > 0.0:
            self.override_active = True
            self.override_cmd = AckermannDrive(
                speed=min(self.teleop_cmd.speed, 2.0),
                steering_angle=self.teleop_cmd.steering_angle,
            )
        elif danger_level == 1 and self.teleop_cmd.speed > 0.0:
            self.override_active = True
            self.override_cmd = AckermannDrive(
                speed=min(self.teleop_cmd.speed, 2.0),
                steering_angle=avoid_steer,
            )
        else:
            self.override_active = False

        if reason != self.status_text:
            self.status_text = reason
            self.get_logger().info(f'[YOLO DECISION] {reason}')

        # Overlay status banner
        banner_color = (0, 0, 255) if danger_level == 2 else (
         (0, 165, 255) if danger_level in (1, 3) else (0, 200, 0)
        )
        cv2.putText(
            bgr, reason, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, banner_color, 2
        )

        # Publish annotated image for RViz2
        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = h
        out_msg.width = w
        out_msg.encoding = 'bgr8'
        out_msg.step = w * 3
        out_msg.data = bgr.tobytes()
        self.img_pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = YoloSafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
