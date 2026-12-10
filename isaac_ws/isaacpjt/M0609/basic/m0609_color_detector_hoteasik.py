import rclpy
import cv2
import numpy as np

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from cv_bridge import CvBridge


class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_id')

        # ==========================================
        # 1. CvBridge
        # ROS Image 메시지를 OpenCV 이미지로 변환
        # ==========================================
        self.bridge = CvBridge()

        # ==========================================
        # 2. Subscriber
        # /rgb 토픽에서 카메라 이미지 수신
        # ==========================================
        self.subscription = self.create_subscription(
            Image,
            '/rgb',
            self.image_callback,
            10
        )

        # ==========================================
        # 3. Publisher
        # 검출된 색상 ID 발행
        #
        # 0 = 미검출
        # 1 = BLUE
        # 2 = GREEN
        # 3 = RED
        # ==========================================
        self.publisher = self.create_publisher(
            Int32,
            '/color_id',
            10
        )

        # ==========================================
        # 4. Color ID
        # ==========================================
        self.color_names = {
            0: 'NONE',
            1: 'BLUE',
            2: 'GREEN',
            3: 'RED'
        }

        # ==========================================
        # 5. HSV Color Range
        #
        # OpenCV HSV 기준
        # H : 0~179
        # S : 0~255
        # V : 0~255
        #
        # 하나의 색상에 여러 범위 설정 가능
        # ==========================================
        self.color_ranges = {

            # BLUE = ID 1
            1: [
                (
                    np.array([100, 100, 100]),
                    np.array([130, 255, 255])
                )
            ],

            # GREEN = ID 2
            2: [
                (
                    np.array([40, 80, 80]),
                    np.array([85, 255, 255])
                )
            ],

            # RED = ID 3
            # Hue의 시작과 끝이 연결되므로 두 범위 사용
            3: [
                (
                    np.array([0, 100, 100]),
                    np.array([10, 255, 255])
                ),
                (
                    np.array([170, 100, 100]),
                    np.array([179, 255, 255])
                )
            ]
        }

        # ==========================================
        # 6. Detection Settings
        # ==========================================

        # 최소 검출 면적
        self.min_area = 100

        # 노이즈 제거 커널
        self.kernel = np.ones(
            (5, 5),
            np.uint8
        )

        self.get_logger().info(
            'HSV Color Detector Started'
        )

    # ==============================================
    # 7. Color Detection
    # HSV 이미지에서 가장 넓은 색상 영역 검출
    # ==============================================
    def detect_color(self, hsv):

        detected_id = 0
        max_area = 0
        detected_contour = None

        # 색상별 검출 면적 기록
        color_areas = {}

        # 모든 색상 검사
        for color_id, ranges in self.color_ranges.items():

            # 각 색상의 마스크 생성
            combined_mask = np.zeros(
                hsv.shape[:2],
                dtype=np.uint8
            )

            # 하나의 색상에 여러 HSV 범위가 있을 수 있음
            for lower, upper in ranges:

                mask = cv2.inRange(
                    hsv,
                    lower,
                    upper
                )

                combined_mask = cv2.bitwise_or(
                    combined_mask,
                    mask
                )

            # 노이즈 제거
            combined_mask = cv2.morphologyEx(
                combined_mask,
                cv2.MORPH_OPEN,
                self.kernel
            )

            # 끊어진 영역 연결
            combined_mask = cv2.morphologyEx(
                combined_mask,
                cv2.MORPH_CLOSE,
                self.kernel
            )

            # 외곽선 검출
            contours, _ = cv2.findContours(
                combined_mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            # 해당 색상에서 가장 큰 영역 찾기
            current_max_area = 0
            current_contour = None

            for contour in contours:

                area = cv2.contourArea(contour)

                if area > current_max_area:

                    current_max_area = area
                    current_contour = contour

            color_areas[color_id] = current_max_area

            # 전체 색상 중 가장 큰 영역 선택
            if (
                current_max_area > max_area
                and current_max_area > self.min_area
            ):

                max_area = current_max_area
                detected_id = color_id
                detected_contour = current_contour

        return (
            detected_id,
            max_area,
            detected_contour,
            color_areas
        )

    # ==============================================
    # 8. Image Callback
    # ROS 이미지 수신 및 처리
    # ==============================================
    def image_callback(self, msg):

        try:

            # ROS Image -> OpenCV BGR
            #
            # cv_bridge가 메시지의 encoding을 참고하여
            # BGR 이미지로 변환
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            # ======================================
            # BGR -> HSV
            # ======================================
            hsv = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2HSV
            )

            # ======================================
            # Color Detection
            # ======================================
            (
                color_id,
                area,
                contour,
                color_areas
            ) = self.detect_color(hsv)

            color_name = self.color_names[color_id]

            # ======================================
            # 9. Visualization
            # 바운딩 박스 및 중심점
            # ======================================

            if contour is not None:

                # 바운딩 박스 좌표
                x, y, w, h = cv2.boundingRect(
                    contour
                )

                # 중심 좌표
                center_x = x + w // 2
                center_y = y + h // 2

                # 바운딩 박스
                cv2.rectangle(
                    frame,
                    (x, y),
                    (x + w, y + h),
                    (0, 255, 0),
                    2
                )

                # 중심점
                cv2.circle(
                    frame,
                    (center_x, center_y),
                    5,
                    (255, 0, 0),
                    -1
                )

                # 검출된 영역 내부의 HSV 평균
                contour_mask = np.zeros(
                    hsv.shape[:2],
                    dtype=np.uint8
                )

                cv2.drawContours(
                    contour_mask,
                    [contour],
                    -1,
                    255,
                    -1
                )

                hsv_values = hsv[contour_mask > 0]

                mean_hsv = np.mean(
                    hsv_values,
                    axis=0
                )

                # 화면 출력
                cv2.putText(
                    frame,
                    f'{color_name} ID:{color_id}',
                    (x, max(y - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f'HSV: {mean_hsv.astype(int)}',
                    (x, y + h + 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    1
                )

            # ======================================
            # 10. ROS Publisher
            # ======================================

            result = Int32()

            result.data = color_id

            self.publisher.publish(result)

            # ======================================
            # 11. Debug Log
            # ======================================

            self.get_logger().info(
                f'Color: {color_name} | '
                f'ID: {color_id} | '
                f'Area: {area:.1f} | '
                f'Blue: {color_areas[1]:.1f} | '
                f'Green: {color_areas[2]:.1f} | '
                f'Red: {color_areas[3]:.1f} | '
                f'Encoding: {msg.encoding}'
            )

            # ======================================
            # 12. Display
            # ======================================

            cv2.imshow(
                'Color Detection',
                frame
            )

            cv2.waitKey(1)

        except Exception as e:

            self.get_logger().error(
                f'Image Processing Error: {e}'
            )

    # ==============================================
    # 13. Shutdown
    # ==============================================
    def destroy_node(self):

        cv2.destroyAllWindows()

        super().destroy_node()


# ================================================
# Main
# ================================================
def main(args=None):

    rclpy.init(args=args)

    node = ColorDetector()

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