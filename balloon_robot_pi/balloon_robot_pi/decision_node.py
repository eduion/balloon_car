import json
import statistics
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32


class DecisionNode(Node):
    """
    Decision node tuned for ~10 FPS YOLO detection.

    Pi camera_node -> /camera/image/compressed
    WSL yolo_node  -> /balloon_detection
    Pi decision_node -> /cmd_car
    """

    def __init__(self):
        super().__init__('decision_node')

        # =========================
        # Safety / timeout
        # =========================
        self.declare_parameter('safety_check_period', 0.2)
        self.declare_parameter('yolo_timeout', 1.0)
        self.declare_parameter('distance_timeout', 1.0)

        # =========================
        # Detection threshold
        # =========================
        self.declare_parameter('min_confidence', 0.5)

        # 用比例，不管 frame 是 640 或 320 都可以用
        self.declare_parameter('center_tolerance_ratio', 0.15)
        self.declare_parameter('close_center_tolerance_ratio', 0.30)

        # =========================
        # Distance thresholds, cm
        # =========================
        self.declare_parameter('emergency_stop_distance', 3.0)
        self.declare_parameter('force_pop_distance', 20.0)
        self.declare_parameter('pop_distance', 30.0)

        self.declare_parameter('valid_distance_min', 2.0)
        self.declare_parameter('valid_distance_max', 200.0)
        self.declare_parameter('distance_buffer_size', 5)

        # =========================
        # Lost detection handling
        # =========================
        # YOLO 約 10 Hz，lost_wait_count=3 約等 0.3 秒
        self.declare_parameter('lost_wait_count', 3)
        self.declare_parameter('lost_recovery_count', 6)
        self.declare_parameter('recovery_turn_duration_ms', 50)

        # =========================
        # Motion durations, ms
        # =========================
        
        self.declare_parameter('search_duration_ms', 50)

        self.declare_parameter('forward_top_duration_ms', 100)
        self.declare_parameter('forward_middle_duration_ms', 80)
        self.declare_parameter('forward_bottom_duration_ms', 60)

        self.declare_parameter('pop_duration_ms', 260)

        self.declare_parameter('turn_small_duration_ms', 30)
        self.declare_parameter('turn_middle_duration_ms', 45)
        self.declare_parameter('turn_large_duration_ms', 60)
        self.declare_parameter('close_turn_duration_ms', 30)

        # =========================
        # Speeds
        # =========================
        self.declare_parameter('search_speed', 0.12)
        self.declare_parameter('turn_speed', 0.12)
        self.declare_parameter('forward_speed', 0.18)
        self.declare_parameter('pop_speed', 0.18)

        # 避免完全一樣的命令太密集重複發
        self.declare_parameter('same_command_min_interval', 0.05)

        # =========================
        # Internal state
        # =========================
        self.state = 'STOPPED'

        self.latest_detection = None
        self.last_yolo_time = None
        self.yolo_seq = 0

        self.distance_buffer = []
        self.last_distance_time = None

        self.lost_count = 0
        self.last_seen_error_x = None
        self.last_seen_col = None
        self.last_seen_row = None
        self.last_track_action = None

        self.last_cmd_action = None
        self.last_cmd_reason = None
        self.last_cmd_time = 0.0

        # =========================
        # Subscribers
        # =========================
        self.detection_sub = self.create_subscription(
            String,
            '/balloon_detection',
            self.detection_callback,
            10
        )

        self.distance_sub = self.create_subscription(
            Float32,
            '/ultrasonic_distance',
            self.distance_callback,
            10
        )

        # =========================
        # Publisher
        # =========================
        self.cmd_pub = self.create_publisher(
            String,
            '/cmd_car',
            10
        )

        # =========================
        # Safety timer
        # =========================
        safety_period = float(self.get_parameter('safety_check_period').value)
        self.safety_timer = self.create_timer(
            safety_period,
            self.safety_check_loop
        )

        self.get_logger().info('decision_node started. Mode: YOLO-triggered, tuned for ~10 FPS detection.')
        self.get_logger().info('Subscribe: /balloon_detection, /ultrasonic_distance')
        self.get_logger().info('Publish: /cmd_car')

    # ============================================================
    # Callback: YOLO detection
    # ============================================================
    def detection_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Invalid JSON from /balloon_detection: {msg.data}')
            self.publish_cmd('STOPPED', 'STOP', 0.0, 0, reason='invalid_yolo_json')
            return
        except Exception as e:
            self.get_logger().warn(f'Failed to parse detection: {e}')
            self.publish_cmd('STOPPED', 'STOP', 0.0, 0, reason='parse_detection_error')
            return

        self.latest_detection = data
        self.last_yolo_time = time.time()
        self.yolo_seq += 1

        self.make_decision_from_detection(data, self.yolo_seq)

    # ============================================================
    # Callback: HC-SR04 distance
    # ============================================================
    def distance_callback(self, msg: Float32):
        distance = float(msg.data)

        valid_min = float(self.get_parameter('valid_distance_min').value)
        valid_max = float(self.get_parameter('valid_distance_max').value)
        buffer_size = int(self.get_parameter('distance_buffer_size').value)

        if valid_min <= distance <= valid_max:
            self.distance_buffer.append(distance)

            if len(self.distance_buffer) > buffer_size:
                self.distance_buffer.pop(0)

            self.last_distance_time = time.time()
        else:
            self.get_logger().debug(f'Ignore invalid distance: {distance:.2f} cm')

    # ============================================================
    # Safety loop
    # ============================================================
    def safety_check_loop(self):
        now = time.time()

        yolo_timeout = float(self.get_parameter('yolo_timeout').value)
        emergency_stop_distance = float(self.get_parameter('emergency_stop_distance').value)

        median_distance = self.get_median_distance()

        if median_distance is not None and median_distance <= emergency_stop_distance:
            self.publish_stop_throttled(
                reason='emergency_stop_distance',
                distance=median_distance,
                min_interval=0.3
            )
            return

        if self.last_yolo_time is None:
            self.publish_stop_throttled(
                reason='no_yolo_message_yet',
                distance=median_distance,
                min_interval=1.0
            )
            return

        if now - self.last_yolo_time > yolo_timeout:
            self.publish_stop_throttled(
                reason='yolo_timeout',
                distance=median_distance,
                min_interval=0.3
            )
            return

    # ============================================================
    # Main decision
    # ============================================================
    def make_decision_from_detection(self, det, yolo_seq):
        median_distance = self.get_median_distance()

        min_confidence = float(self.get_parameter('min_confidence').value)
        emergency_stop_distance = float(self.get_parameter('emergency_stop_distance').value)
        force_pop_distance = float(self.get_parameter('force_pop_distance').value)
        pop_distance = float(self.get_parameter('pop_distance').value)

        search_duration = int(self.get_parameter('search_duration_ms').value)
        forward_top_duration = int(self.get_parameter('forward_top_duration_ms').value)
        forward_middle_duration = int(self.get_parameter('forward_middle_duration_ms').value)
        forward_bottom_duration = int(self.get_parameter('forward_bottom_duration_ms').value)

        pop_duration = int(self.get_parameter('pop_duration_ms').value)
        close_turn_duration = int(self.get_parameter('close_turn_duration_ms').value)
        recovery_turn_duration = int(self.get_parameter('recovery_turn_duration_ms').value)

        search_speed = float(self.get_parameter('search_speed').value)
        turn_speed = float(self.get_parameter('turn_speed').value)
        forward_speed = float(self.get_parameter('forward_speed').value)
        pop_speed = float(self.get_parameter('pop_speed').value)

        detected = bool(det.get('detected', False))
        confidence = float(det.get('confidence', 0.0))

        # ========================================================
        # Rule 1: emergency distance -> STOP
        # ========================================================
        if median_distance is not None and median_distance <= emergency_stop_distance:
            self.publish_cmd(
                state='STOPPED',
                action='STOP',
                speed=0.0,
                duration_ms=0,
                reason='emergency_stop_distance',
                distance=median_distance,
                yolo_seq=yolo_seq
            )
            return

        # ========================================================
        # Rule 2: not detected / low confidence
        # 不要一掉 detection 就 SEARCH，先 STOP/RECOVERY
        # ========================================================
        if (not detected) or confidence < min_confidence:
            self.handle_lost_detection(
                detected=detected,
                confidence=confidence,
                median_distance=median_distance,
                yolo_seq=yolo_seq,
                search_speed=search_speed,
                search_duration=search_duration,
                turn_speed=turn_speed,
                recovery_turn_duration=recovery_turn_duration
            )
            return

        # ========================================================
        # Rule 3: parse detection fields
        # ========================================================
        try:
            center_x = float(det.get('center_x', -1.0))
            center_y = float(det.get('center_y', -1.0))
            frame_width = float(det.get('frame_width', 640.0))
            frame_height = float(det.get('frame_height', 480.0))
            class_name = str(det.get('class_name', ''))
            box_area = float(det.get('box_area', 0.0))
            frame_time = float(det.get('frame_time', 0.0))
            inference_ms = float(det.get('inference_ms', -1.0))
        except Exception as e:
            self.publish_cmd(
                state='STOPPED',
                action='STOP',
                speed=0.0,
                duration_ms=0,
                reason=f'invalid_detection_fields_{e}',
                distance=median_distance,
                yolo_seq=yolo_seq
            )
            return

        if center_x < 0 or center_y < 0 or frame_width <= 0 or frame_height <= 0:
            self.publish_cmd(
                state='STOPPED',
                action='STOP',
                speed=0.0,
                duration_ms=0,
                reason='invalid_center_or_frame',
                distance=median_distance,
                yolo_seq=yolo_seq
            )
            return

        col, row, error_x, center_tolerance_px = self.get_grid_position(
            center_x=center_x,
            center_y=center_y,
            frame_width=frame_width,
            frame_height=frame_height
        )

        abs_error_x = abs(error_x)
        close_tolerance_px = self.get_close_center_tolerance(frame_width)

        # 成功看到氣球，重置 lost 狀態
        self.lost_count = 0
        self.last_seen_error_x = error_x
        self.last_seen_col = col
        self.last_seen_row = row

        # ========================================================
        # Rule 4: Close-distance POP priority
        # 近距離時，不再先 LEFT/RIGHT，先判斷能不能 POP
        # ========================================================
        if median_distance is not None:
            if median_distance <= force_pop_distance:
                self.publish_cmd(
                    state='POPPING',
                    action='POP',
                    speed=pop_speed,
                    duration_ms=pop_duration,
                    reason='force_pop_distance',
                    distance=median_distance,
                    grid_col=col,
                    grid_row=row,
                    error_x=error_x,
                    center_tolerance=center_tolerance_px,
                    close_center_tolerance=close_tolerance_px,
                    class_name=class_name,
                    confidence=confidence,
                    box_area=box_area,
                    frame_time=frame_time,
                    inference_ms=inference_ms,
                    yolo_seq=yolo_seq
                )
                self.last_track_action = 'POP'
                return

            if median_distance <= pop_distance:
                if abs_error_x <= close_tolerance_px:
                    self.publish_cmd(
                        state='POPPING',
                        action='POP',
                        speed=pop_speed,
                        duration_ms=pop_duration,
                        reason='close_distance_and_aligned',
                        distance=median_distance,
                        grid_col=col,
                        grid_row=row,
                        error_x=error_x,
                        center_tolerance=center_tolerance_px,
                        close_center_tolerance=close_tolerance_px,
                        class_name=class_name,
                        confidence=confidence,
                        box_area=box_area,
                        frame_time=frame_time,
                        inference_ms=inference_ms,
                        yolo_seq=yolo_seq
                    )
                    self.last_track_action = 'POP'
                    return

                # 近距離但偏太多，只做很短的微轉
                if error_x < 0:
                    action = 'LEFT'
                else:
                    action = 'RIGHT'

                self.publish_cmd(
                    state='TRACKING_CLOSE',
                    action=action,
                    speed=turn_speed,
                    duration_ms=close_turn_duration,
                    reason='close_distance_micro_turn',
                    distance=median_distance,
                    grid_col=col,
                    grid_row=row,
                    error_x=error_x,
                    center_tolerance=center_tolerance_px,
                    close_center_tolerance=close_tolerance_px,
                    class_name=class_name,
                    confidence=confidence,
                    box_area=box_area,
                    frame_time=frame_time,
                    inference_ms=inference_ms,
                    yolo_seq=yolo_seq
                )
                self.last_track_action = action
                return

        # ========================================================
        # Rule 5: Normal LEFT / RIGHT / FORWARD tracking
        # ========================================================
        if col == 'LEFT':
            duration_ms = self.get_turn_duration(abs_error_x, frame_width)

            self.publish_cmd(
                state='TRACKING',
                action='LEFT',
                speed=turn_speed,
                duration_ms=duration_ms,
                reason=f'grid_{col}_{row}',
                distance=median_distance,
                grid_col=col,
                grid_row=row,
                error_x=error_x,
                center_tolerance=center_tolerance_px,
                close_center_tolerance=close_tolerance_px,
                class_name=class_name,
                confidence=confidence,
                box_area=box_area,
                frame_time=frame_time,
                inference_ms=inference_ms,
                yolo_seq=yolo_seq
            )
            self.last_track_action = 'LEFT'
            return

        if col == 'RIGHT':
            duration_ms = self.get_turn_duration(abs_error_x, frame_width)

            self.publish_cmd(
                state='TRACKING',
                action='RIGHT',
                speed=turn_speed,
                duration_ms=duration_ms,
                reason=f'grid_{col}_{row}',
                distance=median_distance,
                grid_col=col,
                grid_row=row,
                error_x=error_x,
                center_tolerance=center_tolerance_px,
                close_center_tolerance=close_tolerance_px,
                class_name=class_name,
                confidence=confidence,
                box_area=box_area,
                frame_time=frame_time,
                inference_ms=inference_ms,
                yolo_seq=yolo_seq
            )
            self.last_track_action = 'RIGHT'
            return

        # CENTER column -> FORWARD
        if row == 'TOP':
            duration_ms = forward_top_duration
            reason = 'center_top'
        elif row == 'MIDDLE':
            duration_ms = forward_middle_duration
            reason = 'center_middle'
        else:
            duration_ms = forward_bottom_duration
            reason = 'center_bottom'

        self.publish_cmd(
            state='APPROACHING',
            action='FORWARD',
            speed=forward_speed,
            duration_ms=duration_ms,
            reason=reason,
            distance=median_distance,
            grid_col=col,
            grid_row=row,
            error_x=error_x,
            center_tolerance=center_tolerance_px,
            close_center_tolerance=close_tolerance_px,
            class_name=class_name,
            confidence=confidence,
            box_area=box_area,
            frame_time=frame_time,
            inference_ms=inference_ms,
            yolo_seq=yolo_seq
        )
        self.last_track_action = 'FORWARD'

    # ============================================================
    # Lost detection handling
    # ============================================================
    def handle_lost_detection(
        self,
        detected,
        confidence,
        median_distance,
        yolo_seq,
        search_speed,
        search_duration,
        turn_speed,
        recovery_turn_duration
    ):
        self.lost_count += 1

        lost_wait_count = int(self.get_parameter('lost_wait_count').value)
        lost_recovery_count = int(self.get_parameter('lost_recovery_count').value)

        # 前幾幀沒看到：先 STOP 等畫面穩，不要馬上 SEARCH
        if self.lost_count <= lost_wait_count:
            reason = 'balloon_not_detected_wait' if not detected else f'low_confidence_wait_{confidence:.2f}'

            self.publish_cmd(
                state='TRACKING_LOST',
                action='STOP',
                speed=0.0,
                duration_ms=0,
                reason=reason,
                distance=median_distance,
                lost_count=self.lost_count,
                yolo_seq=yolo_seq
            )
            return

        # 接著做小幅 recovery
        if self.lost_count <= lost_recovery_count:
            # 如果上一個動作是 LEFT/RIGHT，可能是轉過頭，所以反向微調
            if self.last_track_action == 'LEFT':
                action = 'RIGHT'
                reason = 'recovery_reverse_last_left'
            elif self.last_track_action == 'RIGHT':
                action = 'LEFT'
                reason = 'recovery_reverse_last_right'
            elif self.last_seen_error_x is not None:
                if self.last_seen_error_x < 0:
                    action = 'LEFT'
                    reason = 'recovery_toward_last_seen_left'
                else:
                    action = 'RIGHT'
                    reason = 'recovery_toward_last_seen_right'
            else:
                action = 'SEARCH'
                reason = 'recovery_no_last_seen_search'

            if action == 'SEARCH':
                speed = search_speed
                duration = search_duration
            else:
                speed = turn_speed
                duration = recovery_turn_duration

            self.publish_cmd(
                state='RECOVERY',
                action=action,
                speed=speed,
                duration_ms=duration,
                reason=reason,
                distance=median_distance,
                lost_count=self.lost_count,
                yolo_seq=yolo_seq
            )
            return

        # 真的連續很多幀都沒看到，才 SEARCH
        self.publish_cmd(
            state='SEARCHING',
            action='SEARCH',
            speed=search_speed,
            duration_ms=search_duration,
            reason='lost_too_many_frames_search',
            distance=median_distance,
            lost_count=self.lost_count,
            yolo_seq=yolo_seq
        )

    # ============================================================
    # Helper: get median distance
    # ============================================================
    def get_median_distance(self):
        if not self.distance_buffer:
            return None

        if self.last_distance_time is None:
            return None

        distance_timeout = float(self.get_parameter('distance_timeout').value)

        if time.time() - self.last_distance_time > distance_timeout:
            return None

        return float(statistics.median(self.distance_buffer))

    # ============================================================
    # Helper: grid position
    # ============================================================
    def get_center_tolerance(self, frame_width):
        ratio = float(self.get_parameter('center_tolerance_ratio').value)
        return max(20.0, frame_width * ratio)

    def get_close_center_tolerance(self, frame_width):
        ratio = float(self.get_parameter('close_center_tolerance_ratio').value)
        return max(50.0, frame_width * ratio)

    def get_grid_position(self, center_x, center_y, frame_width, frame_height):
        center_tolerance = self.get_center_tolerance(frame_width)

        frame_center_x = frame_width / 2.0
        error_x = center_x - frame_center_x

        if error_x < -center_tolerance:
            col = 'LEFT'
        elif error_x > center_tolerance:
            col = 'RIGHT'
        else:
            col = 'CENTER'

        one_third_h = frame_height / 3.0
        two_third_h = frame_height * 2.0 / 3.0

        if center_y < one_third_h:
            row = 'TOP'
        elif center_y < two_third_h:
            row = 'MIDDLE'
        else:
            row = 'BOTTOM'

        return col, row, error_x, center_tolerance

    # ============================================================
    # Helper: turn duration based on x error
    # ============================================================
    def get_turn_duration(self, abs_error_x, frame_width):
        small_duration = int(self.get_parameter('turn_small_duration_ms').value)
        middle_duration = int(self.get_parameter('turn_middle_duration_ms').value)
        large_duration = int(self.get_parameter('turn_large_duration_ms').value)

        large_th = frame_width * 0.28
        middle_th = frame_width * 0.14

        if abs_error_x > large_th:
            return large_duration
        elif abs_error_x > middle_th:
            return middle_duration
        else:
            return small_duration

    # ============================================================
    # Publish STOP with throttle
    # ============================================================
    def publish_stop_throttled(self, reason, distance=None, min_interval=0.5):
        now = time.time()

        if (
            self.last_cmd_action == 'STOP'
            and self.last_cmd_reason == reason
            and now - self.last_cmd_time < min_interval
        ):
            return

        self.publish_cmd(
            state='STOPPED',
            action='STOP',
            speed=0.0,
            duration_ms=0,
            reason=reason,
            distance=distance
        )

    # ============================================================
    # Publish /cmd_car
    # ============================================================
    def publish_cmd(
        self,
        state,
        action,
        speed,
        duration_ms,
        reason='',
        distance=None,
        grid_col=None,
        grid_row=None,
        error_x=None,
        center_tolerance=None,
        close_center_tolerance=None,
        class_name=None,
        confidence=None,
        box_area=None,
        frame_time=None,
        inference_ms=None,
        lost_count=None,
        yolo_seq=None
    ):
        now = time.time()
        same_command_min_interval = float(self.get_parameter('same_command_min_interval').value)

        if (
            action != 'STOP'
            and self.last_cmd_action == action
            and self.last_cmd_reason == reason
            and now - self.last_cmd_time < same_command_min_interval
        ):
            return

        self.state = state

        cmd = {
            'state': state,
            'action': action,
            'speed': float(speed),
            'duration_ms': int(duration_ms),
            'reason': reason,
        }

        if yolo_seq is not None:
            cmd['yolo_seq'] = int(yolo_seq)

        if distance is not None:
            cmd['distance_cm'] = round(float(distance), 2)

        if grid_col is not None:
            cmd['grid_col'] = grid_col

        if grid_row is not None:
            cmd['grid_row'] = grid_row

        if error_x is not None:
            cmd['error_x'] = round(float(error_x), 2)

        if center_tolerance is not None:
            cmd['center_tolerance'] = round(float(center_tolerance), 2)

        if close_center_tolerance is not None:
            cmd['close_center_tolerance'] = round(float(close_center_tolerance), 2)

        if class_name is not None:
            cmd['class_name'] = class_name

        if confidence is not None:
            cmd['confidence'] = round(float(confidence), 3)

        if box_area is not None:
            cmd['box_area'] = round(float(box_area), 2)

        if frame_time is not None and frame_time > 0:
            cmd['frame_time'] = round(float(frame_time), 3)

        if inference_ms is not None and inference_ms >= 0:
            cmd['inference_ms'] = round(float(inference_ms), 1)

        if lost_count is not None:
            cmd['lost_count'] = int(lost_count)

        msg = String()
        msg.data = json.dumps(cmd)
        self.cmd_pub.publish(msg)

        self.last_cmd_action = action
        self.last_cmd_reason = reason
        self.last_cmd_time = now

        log_text = f'state={state}, action={action}, duration={duration_ms}ms, reason={reason}'

        if yolo_seq is not None:
            log_text += f', yolo_seq={yolo_seq}'

        if grid_col is not None and grid_row is not None:
            log_text += f', grid={grid_col}_{grid_row}'

        if error_x is not None:
            log_text += f', error_x={error_x:.1f}'

        if distance is not None:
            log_text += f', distance={distance:.1f}cm'

        if confidence is not None:
            log_text += f', conf={confidence:.2f}'

        if lost_count is not None:
            log_text += f', lost_count={lost_count}'

        self.get_logger().info(log_text)


def main(args=None):
    rclpy.init(args=args)

    node = DecisionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_cmd(
                state='STOPPED',
                action='STOP',
                speed=0.0,
                duration_ms=0,
                reason='node_shutdown'
            )
        except Exception:
            pass

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
