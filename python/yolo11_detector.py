"""YOLO11 person detection on Ascend 310B4 through pyACL.

The model is an Ultralytics YOLO11 export without embedded NMS: ATC accepts
the ONNX graph and the device program performs the box decode and NMS.  Only
pyACL, NumPy and OpenCV are required, so no PyTorch or Ultralytics installation
is needed on the vehicle.

Example ATC conversion (CANN 7.0):

    atc --model=yolo11n.onnx --framework=5 --output=yolo11n \
        --soc_version=Ascend310B4 --input_shape="images:1,3,640,640" \
        --precision_mode=allow_fp32_to_fp16
"""
from __future__ import annotations

import argparse
import atexit
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

INPUT_SIZE = 640
PERSON_CLASS_ID = 0
DEFAULT_CONF_THRESHOLD = 0.50

# pyACL data type values (acl.h).  Model outputs are normally float32.
ACL_FLOAT = 0
ACL_FLOAT16 = 1
ACL_INT8 = 2
ACL_INT32 = 3
ACL_UINT8 = 4
ACL_INT16 = 6
ACL_UINT16 = 7
ACL_UINT32 = 8
ACL_INT64 = 9
ACL_UINT64 = 10
ACL_DOUBLE = 11
ACL_BOOL = 12
ACL_MEM_MALLOC_HUGE_FIRST = 0
ACL_MEMCPY_HOST_TO_DEVICE = 1

ACL_DTYPES = {
    ACL_FLOAT: np.float32,
    ACL_FLOAT16: np.float16,
    ACL_INT8: np.int8,
    ACL_INT32: np.int32,
    ACL_UINT8: np.uint8,
    ACL_INT16: np.int16,
    ACL_UINT16: np.uint16,
    ACL_UINT32: np.uint32,
    ACL_INT64: np.int64,
    ACL_UINT64: np.uint64,
    ACL_DOUBLE: np.float64,
    ACL_BOOL: np.bool_,
}

COCO_NAMES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train',
    'truck', 'boat', 'traffic light', 'fire hydrant', 'stop sign',
    'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow',
    'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella', 'handbag',
    'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball', 'kite',
    'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
    'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon',
    'bowl', 'banana', 'apple', 'sandwich', 'orange', 'broccoli', 'carrot',
    'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch', 'potted plant',
    'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote',
    'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


def letterbox(image, size=INPUT_SIZE):
    """Resize and centre-pad a BGR frame as Ultralytics does.

    Returns the padded frame, the resize gain and the (left, top) padding.
    """
    if image is None or image.ndim != 3 or image.shape[2] != 3:
        raise ValueError('Expected a BGR image with three channels')
    height, width = image.shape[:2]
    if height < 1 or width < 1:
        raise ValueError('Image width and height must be positive')
    gain = min(size / height, size / width)
    new_width = max(1, int(round(width * gain)))
    new_height = max(1, int(round(height * gain)))
    if (width, height) != (new_width, new_height):
        image = cv2.resize(image, (new_width, new_height), interpolation=cv2.INTER_LINEAR)
    pad_width = (size - new_width) / 2
    pad_height = (size - new_height) / 2
    left = int(round(pad_width - 0.1))
    right = int(round(pad_width + 0.1))
    top = int(round(pad_height - 0.1))
    bottom = int(round(pad_height + 0.1))
    if left or right or top or bottom:
        image = cv2.copyMakeBorder(image, top, bottom, left, right,
                                   cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return image, gain, (left, top)


def preprocess(image, size=INPUT_SIZE):
    """Convert a BGR frame to the RGB NCHW float input expected by YOLO11."""
    padded, gain, pad = letterbox(image, size)
    tensor = cv2.dnn.blobFromImage(padded, scalefactor=1.0 / 255.0, swapRB=True, crop=False)
    return np.ascontiguousarray(tensor), gain, pad


def decode(output, conf_threshold, iou_threshold, class_ids, image_shape,
           gain, pad, max_detections=100):
    """Decode raw YOLO11 output to detections in the original frame.

    ``output`` is the Ultralytics box head shaped (1, 4 + classes, anchors):
    xywh in letterbox pixels followed by per-class scores.  Returns tuples of
    ``(x1, y1, x2, y2, confidence, class_id)``.
    """
    predictions = np.asarray(output)
    if predictions.ndim == 3:
        if predictions.shape[0] != 1:
            raise ValueError('YOLO11 detection expects batch size 1')
        predictions = predictions[0]
    if predictions.ndim != 2 or predictions.shape[0] < 5:
        raise ValueError(f'Unexpected YOLO11 output shape: {predictions.shape}')

    num_classes = predictions.shape[0] - 4
    if class_ids is None:
        class_ids = range(num_classes)
    ids = np.asarray(list(class_ids), dtype=np.int64)
    if ids.size == 0 or ids.min() < 0 or ids.max() >= num_classes:
        raise ValueError('Class filter is outside the model output range')

    columns = predictions.T
    scores = columns[:, 4 + ids]
    labels = scores.argmax(axis=1)
    confidences = scores[np.arange(scores.shape[0]), labels]
    keep = confidences >= float(conf_threshold)
    if not np.any(keep):
        return []

    boxes = columns[keep, :4].astype(np.float32)
    confidences = confidences[keep].astype(np.float32)
    labels = ids[labels[keep]]
    x_scale = float(gain)
    y_scale = float(gain)
    x1 = (boxes[:, 0] - boxes[:, 2] / 2 - pad[0]) / x_scale
    y1 = (boxes[:, 1] - boxes[:, 3] / 2 - pad[1]) / y_scale
    x2 = (boxes[:, 0] + boxes[:, 2] / 2 - pad[0]) / x_scale
    y2 = (boxes[:, 1] + boxes[:, 3] / 2 - pad[1]) / y_scale
    height, width = image_shape[:2]
    x1 = np.clip(x1, 0, width)
    y1 = np.clip(y1, 0, height)
    x2 = np.clip(x2, 0, width)
    y2 = np.clip(y2, 0, height)

    boxes_xyxy = np.stack((x1, y1, x2, y2), axis=1)
    valid = (boxes_xyxy[:, 2] - boxes_xyxy[:, 0] > 0) & (boxes_xyxy[:, 3] - boxes_xyxy[:, 1] > 0)
    boxes_xyxy = boxes_xyxy[valid]
    confidences = confidences[valid]
    labels = labels[valid]
    if len(confidences) == 0:
        return []

    nms_boxes = [[float(x), float(y), float(w), float(h)] for x, y, w, h in
                 np.concatenate((boxes_xyxy[:, :2],
                                 boxes_xyxy[:, 2:] - boxes_xyxy[:, :2]), axis=1)]
    indices = cv2.dnn.NMSBoxes(nms_boxes, confidences.tolist(),
                               float(conf_threshold), float(iou_threshold))
    indices = np.asarray(indices, dtype=np.int64).reshape(-1)
    if indices.size > max_detections:
        order = np.argsort(-confidences[indices])[:max_detections]
        indices = indices[order]
    return [(float(boxes_xyxy[i, 0]), float(boxes_xyxy[i, 1]),
             float(boxes_xyxy[i, 2]), float(boxes_xyxy[i, 3]),
             float(confidences[i]), int(labels[i])) for i in indices]


class _AclSession:
    """Minimal reusable pyACL inference session for one fixed-shape OM."""

    def __init__(self, model_path):
        import acl

        self.acl = acl
        self._closed = False
        self._bound_thread = None
        self.context = None
        self.model_id = None
        self.model_desc = None
        self.input_dataset = None
        self.output_dataset = None
        self._input_buffers = []
        self._output_buffers = []
        self._input_device = None
        self._output_device = []

        self._check('acl.init', acl.init())
        self._check('acl.rt.set_device', acl.rt.set_device(0))
        self.context, ret = acl.rt.create_context(0)
        self._check('acl.rt.create_context', ret)
        self.model_id, ret = acl.mdl.load_from_file(str(model_path))
        self._check('acl.mdl.load_from_file', ret)
        self.model_desc = acl.mdl.create_desc()
        self._check('acl.mdl.get_desc', acl.mdl.get_desc(self.model_desc, self.model_id))

        if acl.mdl.get_num_inputs(self.model_desc) != 1:
            raise ValueError('YOLO11 OM must have exactly one input')
        dims = acl.mdl.get_input_dims(self.model_desc, 0)
        self.input_shape = tuple(int(value) for value in dims[0]['dims'])
        if len(self.input_shape) != 4 or self.input_shape[0] != 1 or self.input_shape[1] != 3:
            raise ValueError(f'Unexpected YOLO11 input shape: {self.input_shape}')
        input_dtype = acl.mdl.get_input_data_type(self.model_desc, 0)
        if input_dtype not in ACL_DTYPES:
            raise ValueError(f'Unsupported YOLO11 input datatype: {input_dtype}')
        self.input_dtype = ACL_DTYPES[input_dtype]

        output_count = acl.mdl.get_num_outputs(self.model_desc)
        if output_count != 1:
            raise ValueError(f'YOLO11 OM must have exactly one output, got {output_count}')
        self.output_shapes = []
        self.output_dtypes = []
        for index in range(output_count):
            dims = acl.mdl.get_output_dims(self.model_desc, index)
            self.output_shapes.append(tuple(int(value) for value in dims[0]['dims']))
            dtype = acl.mdl.get_output_data_type(self.model_desc, index)
            if dtype not in ACL_DTYPES:
                raise ValueError(f'Unsupported YOLO11 output datatype: {dtype}')
            self.output_dtypes.append(ACL_DTYPES[dtype])

        input_size = int(np.prod(self.input_shape)) * np.dtype(self.input_dtype).itemsize
        self._input_device, ret = acl.rt.malloc(input_size, ACL_MEM_MALLOC_HUGE_FIRST)
        self._check('acl.rt.malloc input', ret)
        self.input_dataset = acl.mdl.create_dataset()
        self._input_buffers.append(acl.create_data_buffer(self._input_device, input_size))
        _, ret = acl.mdl.add_dataset_buffer(self.input_dataset, self._input_buffers[-1])
        self._check('acl.mdl.add_dataset_buffer input', ret)

        self.output_dataset = acl.mdl.create_dataset()
        for index in range(output_count):
            output_size = acl.mdl.get_output_size_by_index(self.model_desc, index)
            device, ret = acl.rt.malloc(output_size, ACL_MEM_MALLOC_HUGE_FIRST)
            self._check('acl.rt.malloc output', ret)
            self._output_device.append(device)
            buffer = acl.create_data_buffer(device, output_size)
            self._output_buffers.append(buffer)
            _, ret = acl.mdl.add_dataset_buffer(self.output_dataset, buffer)
            self._check('acl.mdl.add_dataset_buffer output', ret)

    @staticmethod
    def _check(message, ret):
        if ret != 0:
            raise RuntimeError(f'{message} failed with ACL error {ret}')

    def _bind(self):
        ident = threading.get_ident()
        if self._bound_thread != ident:
            # The patrol worker calls infer() from its own thread. pyACL keeps
            # the device and context binding per thread, so establish both on
            # the first call from each thread.
            self._check('acl.rt.set_device', self.acl.rt.set_device(0))
            self._check('acl.rt.set_context', self.acl.rt.set_context(self.context))
            self._bound_thread = ident

    def infer(self, tensor):
        self._bind()
        tensor = np.ascontiguousarray(tensor, dtype=self.input_dtype)
        if tuple(tensor.shape) != self.input_shape:
            raise ValueError(f'Input shape {tensor.shape} does not match {self.input_shape}')
        payload = tensor.tobytes()
        host_ptr = self.acl.util.bytes_to_ptr(payload)
        size = tensor.nbytes
        self._check('acl.rt.memcpy input',
                    self.acl.rt.memcpy(self._input_device, size, host_ptr, size,
                                       ACL_MEMCPY_HOST_TO_DEVICE))
        started = time.monotonic()
        self._check('acl.mdl.execute',
                    self.acl.mdl.execute(self.model_id, self.input_dataset, self.output_dataset))
        self.last_execute_seconds = time.monotonic() - started
        outputs = []
        for index in range(len(self._output_buffers)):
            buffer = self.acl.mdl.get_dataset_buffer(self.output_dataset, index)
            address = self.acl.get_data_buffer_addr(buffer)
            size = self.acl.get_data_buffer_size(buffer)
            raw = self.acl.util.ptr_to_bytes(address, size)
            array = np.frombuffer(raw, dtype=self.output_dtypes[index])
            outputs.append(array.reshape(self.output_shapes[index]))
        return outputs

    def close(self):
        if self._closed:
            return
        self._closed = True
        acl = self.acl
        for dataset, buffers in ((self.input_dataset, self._input_buffers),
                                 (self.output_dataset, self._output_buffers)):
            if dataset is not None:
                for buffer in buffers:
                    acl.destroy_data_buffer(buffer)
                acl.mdl.destroy_dataset(dataset)
        self.input_dataset = self.output_dataset = None
        if self._input_device is not None:
            acl.rt.free(self._input_device)
            self._input_device = None
        for device in self._output_device:
            acl.rt.free(device)
        self._output_device = []
        if self.model_id is not None:
            acl.mdl.unload(self.model_id)
            self.model_id = None
        if self.model_desc is not None:
            acl.mdl.destroy_desc(self.model_desc)
            self.model_desc = None
        if self.context is not None:
            acl.rt.destroy_context(self.context)
            self.context = None
        acl.rt.reset_device(0)
        acl.finalize()


class Yolo11Detector:
    """Load a YOLO11 OM once and detect objects in BGR frames."""

    def __init__(self, model_path, conf_threshold=DEFAULT_CONF_THRESHOLD, iou_threshold=0.45,
                 max_detections=100):
        model_path = Path(model_path).expanduser()
        if not model_path.is_file():
            raise FileNotFoundError(f'YOLO11 model not found: {model_path}')
        self.model_path = model_path
        self.conf_threshold = float(conf_threshold)
        self.iou_threshold = float(iou_threshold)
        self.max_detections = int(max_detections)
        if not 0 <= self.conf_threshold <= 1 or not 0 <= self.iou_threshold <= 1:
            raise ValueError('Detection thresholds must be between 0 and 1')
        if self.max_detections < 1:
            raise ValueError('max_detections must be positive')
        self.session = _AclSession(model_path)
        if len(self.session.input_shape) != 4 or self.session.input_shape[2] != self.session.input_shape[3]:
            raise ValueError(f'YOLO11 input must be square: {self.session.input_shape}')
        self.input_size = self.session.input_shape[2]
        atexit.register(self.close)

    @property
    def output_shape(self):
        return self.session.output_shapes[0]

    def detect(self, frame, class_ids=(PERSON_CLASS_ID,)):
        started = time.monotonic()
        input_tensor, gain, pad = preprocess(frame, self.input_size)
        output = self.session.infer(input_tensor)[0]
        boxes = decode(output, self.conf_threshold, self.iou_threshold, class_ids,
                       frame.shape, gain, pad, self.max_detections)
        self.last_latency_ms = (time.monotonic() - started) * 1000.0
        return boxes

    def close(self):
        if getattr(self, 'session', None) is not None:
            self.session.close()
            self.session = None


def patrol_person_detector(config):
    """patrol_detection factory: report a person presence as one event label."""
    config = dict(config)
    model_path = config.get('model_path', config.get('model', 'weights/yolo11n.om'))
    if not Path(str(model_path)).is_absolute():
        model_path = Path(__file__).resolve().parent / model_path
    detector = Yolo11Detector(
        model_path,
        conf_threshold=config.get('conf_threshold', DEFAULT_CONF_THRESHOLD),
        iou_threshold=config.get('iou_threshold', 0.45),
        max_detections=config.get('max_detections', 100),
    )
    class_ids = config.get('class_ids', [PERSON_CLASS_ID])
    if isinstance(class_ids, int):
        class_ids = [class_ids]
    if PERSON_CLASS_ID not in class_ids:
        raise ValueError('patrol_person_detector requires COCO person class 0')
    label = str(config.get('label', 'person'))
    message = str(config.get('message', '发现疑似陌生人员'))
    if not label or not message:
        raise ValueError('label and message must be nonempty')

    def infer(frame):
        # The optional box list lets the web preview overlay the same result
        # without running a second NPU inference. Coordinates are normalized.
        infer.last_detections = []
        detections = detector.detect(frame, class_ids=class_ids)
        height, width = frame.shape[:2]
        infer.last_detections = [
            {'label': COCO_NAMES[class_id] if 0 <= class_id < len(COCO_NAMES) else str(class_id),
             'confidence': float(confidence),
             'box': [max(0.0, min(1.0, x1 / width)),
                     max(0.0, min(1.0, y1 / height)),
                     max(0.0, min(1.0, x2 / width)),
                     max(0.0, min(1.0, y2 / height))]}
            for x1, y1, x2, y2, confidence, class_id in detections
        ]
        if not detections:
            return {}
        best = max(entry[4] for entry in detections)
        return {label: f'{message}：检测到 {len(detections)} 人，最高置信度 {best:.2f}'}

    infer.last_detections = []
    infer.detector = detector
    return infer


def _draw(image, detections):
    for x1, y1, x2, y2, confidence, class_id in detections:
        color = (0, 220, 0) if class_id == PERSON_CLASS_ID else (0, 180, 255)
        cv2.rectangle(image, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
        name = COCO_NAMES[class_id] if 0 <= class_id < len(COCO_NAMES) else str(class_id)
        cv2.putText(image, f'{name} {confidence:.2f}', (int(x1), max(18, int(y1) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    return image


def main(argv=None):
    parser = argparse.ArgumentParser(description='Run YOLO11 on an image with Ascend pyACL')
    parser.add_argument('--model', default='weights/yolo11n.om')
    parser.add_argument('--image', required=True)
    parser.add_argument('--class-ids', default=str(PERSON_CLASS_ID),
                        help='comma-separated class filters; use empty for all')
    parser.add_argument('--conf', type=float, default=DEFAULT_CONF_THRESHOLD)
    parser.add_argument('--iou', type=float, default=0.45)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--save')
    args = parser.parse_args(argv)

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit(f'Could not read image: {args.image}')
    class_ids = [int(value) for value in args.class_ids.split(',')] if args.class_ids else None
    detector = Yolo11Detector(args.model, conf_threshold=args.conf, iou_threshold=args.iou)
    detections = []
    latencies = []
    for _ in range(max(1, args.repeat)):
        started = time.monotonic()
        detections = detector.detect(image, class_ids=class_ids)
        latencies.append((time.monotonic() - started) * 1000.0)
    result = {
        'image': args.image,
        'count': len(detections),
        'detections': [
            {'class_id': class_id, 'name': COCO_NAMES[class_id] if 0 <= class_id < len(COCO_NAMES) else str(class_id),
             'confidence': round(confidence, 4),
             'box': [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)]}
            for x1, y1, x2, y2, confidence, class_id in detections],
        'mean_ms': round(float(np.mean(latencies)), 2),
        'min_ms': round(float(np.min(latencies)), 2),
        'max_ms': round(float(np.max(latencies)), 2),
        'acl_execute_ms': round(detector.session.last_execute_seconds * 1000.0, 2),
        'input_shape': list(detector.session.input_shape),
        'output_shape': list(detector.session.output_shapes[0]),
    }
    if args.save:
        _draw(image, detections)
        cv2.imwrite(args.save, image)
        result['saved'] = args.save
    print(json.dumps(result, ensure_ascii=False, indent=2))
    detector.close()


if __name__ == '__main__':
    main()
