"""Vehicle smoke test: load the patrol factory and run the camera worker on one frame."""
import argparse
import json
import sys
import time

import cv2

from patrol_detection import load_detector
from yolo11_detector import DEFAULT_CONF_THRESHOLD


class StillCamera:
    """Serve the same image while advancing timestamps, matching a live frame feed."""

    def __init__(self, image):
        self.image = image

    def read(self):
        return self.image.copy(), time.monotonic()

    def check_fresh(self):
        return None


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', default='weights/yolo11n.om')
    parser.add_argument('--image', required=True)
    parser.add_argument('--conf', type=float, default=DEFAULT_CONF_THRESHOLD)
    parser.add_argument('--iou', type=float, default=0.45)
    parser.add_argument('--expect-event', action='store_true')
    parser.add_argument('--timeout', type=float, default=20.0)
    args = parser.parse_args(argv)

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit(f'Could not read image: {args.image}')
    config = {
        'factory': 'yolo11_detector:patrol_person_detector',
        'model_path': args.model,
        'conf_threshold': args.conf,
        'iou_threshold': args.iou,
        'class_ids': [0],
        'label': 'person',
        'message': '发现疑似陌生人员',
    }
    worker = load_detector(StillCamera(image), config, lambda text: print(text, file=sys.stderr))
    worker.start()
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline and not worker.ready():
            time.sleep(0.1)
        events = []
        for _ in range(8):
            event = worker.poll()
            if event is not None:
                events.append(event)
            time.sleep(0.15)
        detector = worker.infer.detector
        result = {
            'image': args.image,
            'ready': worker.ready(),
            'events': events,
            'latency_ms': round(detector.last_latency_ms, 2),
            'input_shape': list(detector.session.input_shape),
            'output_shape': list(detector.session.output_shapes[0]),
            'snapshot': worker.snapshot(),
        }
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result['ready'] or (args.expect_event and not events):
            return 1
        return 0
    finally:
        worker.close()


if __name__ == '__main__':
    sys.exit(main())
