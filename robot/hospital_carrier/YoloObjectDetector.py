import numpy as np
import cv2
from ultralytics import YOLO


class YoloObjectDetector:
    """YOLO-based object detector for RealSense camera streams."""
    
    def __init__(self, model_name="yolov8n.pt", confidence=0.5):
        """
        Initialize YOLO detector.
        
        Args:
            model_name: YOLO model (yolov8n, yolov8s, yolov8m, yolov8l, yolov8x)
            confidence: Detection confidence threshold
        """
        self.model = YOLO(model_name)
        self.confidence = confidence
    
    def detect(self, color_image, depth_vertices=None):
        """
        Detect objects in color image.
        
        Args:
            color_image: BGR image from camera
            depth_vertices: Optional 3D vertex map for depth information
            
        Returns:
            detections: List of detection boxes with confidence scores
            color_image: Annotated image with bounding boxes
        """
        results = self.model(color_image, conf=self.confidence, verbose=False)
        detections = []
        
        if len(results) > 0:
            boxes = results[0].boxes
            
            for box in boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf = float(box.conf[0])
                cls = int(box.cls[0])
                
                detection = {
                    'bbox': (x1, y1, x2, y2),
                    'confidence': conf,
                    'class': cls,
                    'class_name': results[0].names[cls],
                    'width': x2 - x1,
                    'height': y2 - y1
                }
                
                # Calculate height in meters if depth data available
                if depth_vertices is not None:
                    try:
                        obj_points = depth_vertices[y1:y2, x1:x2].reshape(-1, 3)
                        zs = obj_points[:, 2]
                        valid_z = zs[(zs > 0.1) & (zs < 10)]
                        
                        if len(valid_z) > 0:
                            z_median = np.median(valid_z)
                            ys = obj_points[:, 1]
                            valid_points = ys[(zs > z_median - 1) & (zs < z_median + 1)]
                            
                            if len(valid_points) > 0:
                                height_m = np.amax(valid_points) - np.amin(valid_points)
                                detection['height_m'] = float("{:.2f}".format(height_m))
                    except Exception as e:
                        print(f"[DEBUG] Depth calculation error: {e}")
                
                detections.append(detection)
        
        return detections, results[0].plot()
    
    def draw_detections(self, color_image, detections):
        """Draw bounding boxes on image."""
        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            cv2.rectangle(color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            
            label = f"{det['class_name']}: {det['confidence']:.2f}"
            if 'height_m' in det:
                label += f" H:{det['height_m']}m"
            
            cv2.putText(color_image, label, (x1, y1 - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        
        return color_image
