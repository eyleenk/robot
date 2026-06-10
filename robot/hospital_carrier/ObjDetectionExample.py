import pyrealsense2 as rs
import numpy as np
import cv2
from hospital_carrier.YoloObjectDetector import YoloObjectDetector

W = 848
H = 480


def main():
    """Main function for YOLO object detection with RealSense camera."""
    # Configure depth and color streams
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, W, H, rs.format.z16, 30)
    config.enable_stream(rs.stream.color, W, H, rs.format.bgr8, 30)

    print("[INFO] start streaming...")
    pipeline.start(config)

    aligned_stream = rs.align(rs.stream.color)
    point_cloud = rs.pointcloud()

    print("[INFO] loading YOLO model...")
    detector = YoloObjectDetector(model_name="yolov8n.pt", confidence=0.5)

    try:
        while True:
            frames = pipeline.wait_for_frames()
            frames = aligned_stream.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame().as_depth_frame()

            points = point_cloud.calculate(depth_frame)
            verts = np.asanyarray(points.get_vertices()).view(np.float32).reshape(-1, W, 3)

            depth_image = np.asanyarray(depth_frame.get_data())
            if not np.any(depth_image):
                continue

            print("[INFO] found a valid depth frame")
            color_image = np.asanyarray(color_frame.get_data())

            detections, annotated_image = detector.detect(color_image, depth_vertices=verts)

            print(f"[INFO] detected {len(detections)} objects")
            for det in detections:
                print(f"  - {det['class_name']}: confidence={det['confidence']:.2f}", end="")
                if 'height_m' in det:
                    print(f", height={det['height_m']}m")
                else:
                    print()

            cv2.namedWindow('YOLO Detection', cv2.WINDOW_AUTOSIZE)
            cv2.imshow('YOLO Detection', annotated_image)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()