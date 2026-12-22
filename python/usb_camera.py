"""Native MJPEG capture from a separate USB camera."""

import cv2

DEFAULT_WEBCAM = '/dev/v4l/by-id/usb-GH-250528-Y_Q8_HD_Webcam-video-index0'


def usb_frames(stop_requested, device, width=640, height=360, fps=30):
    """Yield native MJPEG frames from a V4L2 capture device."""
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError(f'无法打开 USB 摄像头：{device}')
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        camera.set(cv2.CAP_PROP_FPS, fps)
        if not camera.set(cv2.CAP_PROP_CONVERT_RGB, 0):
            raise RuntimeError('USB 摄像头无法输出原始 MJPEG')
        size = f'{int(camera.get(cv2.CAP_PROP_FRAME_WIDTH))}×{int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))}'
        while not stop_requested():
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError('USB 摄像头无法取流，请检查连接及 USB 带宽')
            jpeg = frame.tobytes()
            end = jpeg.rfind(b'\xff\xd9')
            if jpeg.startswith(b'\xff\xd8') and end >= 0:
                yield jpeg[:end + 2], size
    finally:
        camera.release()
