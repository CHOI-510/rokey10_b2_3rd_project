"""학습한 yolo26s-seg(13종)로 이미지 · 폴더 · 영상 · 웹캠 · ROS2 이미지 토픽에서 세그멘테이션과 BBox 를 확인한다.

예)
  # 이미지/폴더 (결과 저장)
  python predict_seg13.py --source ~/3rd_project_ws/data/seg13/ds_10k/images/test --save-dir /tmp/seg13_out --max 20
  # 화면 창으로 보기 (q 종료)
  python predict_seg13.py --source 0 --show            # 웹캠
  # Isaac Sim 월드의 카메라 (ROS2 · 시스템 ROS 를 먼저 source)
  source /opt/ros/jazzy/setup.bash
  PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages python predict_seg13.py --ros-topic wrist_cam/rgb --show

ROS2 모드는 결과 이미지를 `seg13/overlay` 토픽으로도 내보내므로 rqt_image_view 로 볼 수 있다.
가중치(.pt)는 Git 에 없다(외부 저장소). 기본 경로는 이 PC 의 학습 결과.
"""
import argparse
import glob
import os
import sys
import time

import cv2
import numpy as np
from ultralytics import YOLO

DEFAULT_W = os.path.expanduser('~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt')
ap = argparse.ArgumentParser()
ap.add_argument('--weights', default=DEFAULT_W)
ap.add_argument('--source', default='', help='이미지/폴더/영상 경로 또는 웹캠 번호(0)')
ap.add_argument('--ros-topic', default='', help='sensor_msgs/Image 토픽 (예: wrist_cam/rgb)')
ap.add_argument('--conf', type=float, default=0.25, help='확신도 하한 (낮추면 더 많이 잡지만 오검출도 늘어남)')
ap.add_argument('--imgsz', type=int, default=640)
ap.add_argument('--show', action='store_true', help='화면 창으로 표시')
ap.add_argument('--save-dir', default='', help='결과 이미지 저장 폴더')
ap.add_argument('--max', type=int, default=0, help='최대 처리 장수 (0=전부)')
ap.add_argument('--no-masks', action='store_true', help='마스크 없이 BBox 만 그리기')
args = ap.parse_args()

model = YOLO(args.weights)
names = model.names


def infer(bgr):
    t = time.time()
    res = model.predict(bgr, imgsz=args.imgsz, conf=args.conf, retina_masks=True, verbose=False)[0]
    ms = (time.time() - t) * 1000
    out = res.plot(masks=not args.no_masks)
    dets = []
    for i, b in enumerate(res.boxes):
        dets.append((names[int(b.cls)], float(b.conf), [round(float(v), 1) for v in b.xyxy[0]]))
    return out, dets, ms


def report(tag, dets, ms):
    s = ', '.join(f'{n} {c:.2f}' for n, c, _ in dets) or '검출 없음'
    print(f'[{tag}] {ms:.0f}ms · {len(dets)}개 · {s}', flush=True)


if args.ros_topic:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    class SegNode(Node):
        def __init__(self):
            super().__init__('seg13_viewer')
            self.pub = self.create_publisher(Image, 'seg13/overlay', 1)
            camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.sub = self.create_subscription(Image, args.ros_topic, self.cb, camera_qos)
            self.n = 0
            self.get_logger().info(f'구독: {args.ros_topic} → 결과: seg13/overlay')

        def cb(self, m):
            ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(m.encoding)
            if ch is None:
                self.get_logger().warn(f'지원하지 않는 인코딩: {m.encoding}')
                return
            row_bytes = m.width * ch
            if m.height == 0 or m.width == 0 or m.step < row_bytes or len(m.data) != m.height * m.step:
                self.get_logger().warn(
                    f'잘못된 이미지 레이아웃: {m.width}x{m.height} {m.encoding}, '
                    f'step={m.step}, data={len(m.data)} bytes'
                )
                return
            rows = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)
            img = rows[:, :row_bytes].reshape(m.height, m.width, ch)
            bgr = {'rgb8': lambda x: x[..., ::-1], 'bgr8': lambda x: x, 'rgba8': lambda x: x[..., 2::-1],
                   'bgra8': lambda x: x[..., :3]}[m.encoding](img)
            out, dets, ms = infer(np.ascontiguousarray(bgr))
            report(f'frame{self.n}', dets, ms)
            o = Image()
            o.header = m.header
            o.height, o.width, o.encoding = out.shape[0], out.shape[1], 'bgr8'
            o.step = out.shape[1] * 3
            o.data = out.tobytes()
            self.pub.publish(o)
            if args.save_dir:
                os.makedirs(args.save_dir, exist_ok=True)
                cv2.imwrite(os.path.join(args.save_dir, f'frame{self.n:05d}.jpg'), out)
            if args.show:
                cv2.imshow('seg13', out)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    raise KeyboardInterrupt
            self.n += 1
            if args.max and self.n >= args.max:
                raise KeyboardInterrupt

    rclpy.init()
    node = SegNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0)

src = args.source
if not src:
    ap.error('--source 또는 --ros-topic 이 필요합니다')
if src.isdigit() or os.path.splitext(src)[1].lower() in ('.mp4', '.avi', '.mkv', '.mov'):
    cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
    n = 0
    while cap.isOpened():
        ok, frame = cap.read()
        if not ok:
            break
        out, dets, ms = infer(frame)
        report(f'frame{n}', dets, ms)
        if args.save_dir:
            os.makedirs(args.save_dir, exist_ok=True)
            cv2.imwrite(os.path.join(args.save_dir, f'frame{n:05d}.jpg'), out)
        if args.show:
            cv2.imshow('seg13', out)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        n += 1
        if args.max and n >= args.max:
            break
else:
    files = sorted(glob.glob(os.path.join(src, '*'))) if os.path.isdir(src) else [src]
    files = [f for f in files if os.path.splitext(f)[1].lower() in ('.png', '.jpg', '.jpeg', '.bmp')]
    if args.max:
        files = files[:args.max]
    for f in files:
        out, dets, ms = infer(cv2.imread(f))
        report(os.path.basename(f), dets, ms)
        if args.save_dir:
            os.makedirs(args.save_dir, exist_ok=True)
            cv2.imwrite(os.path.join(args.save_dir, os.path.basename(f)), out)
        if args.show:
            cv2.imshow('seg13', out)
            if cv2.waitKey(0) & 0xFF == ord('q'):
                break
