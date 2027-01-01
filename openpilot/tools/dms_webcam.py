"""Mac webcam demo. Run with python -m openpilot.tools.dms_webcam."""
import argparse
import time

import cv2
import numpy as np
from tinygrad import Tensor

from openpilot.common.realtime import DT_DMON
from openpilot.common.transformations.camera import _os_fisheye
from openpilot.common.transformations.model import DM_INPUT_SIZE
from openpilot.selfdrive.modeld import dmonitoringmodeld as model
from openpilot.selfdrive.monitoring.policy import DriverMonitoring

WINDOW = "openpilot DMS | webcam simulation"


class Demo:
  def __init__(self):
    self.width, self.height = _os_fisheye.width, _os_fisheye.height
    self.model = model.ModelState(self.width, self.height)
    if self.model.DEV != 'METAL':
      raise RuntimeError(f'Expected Metal DMS model, got {self.model.DEV}')
    stride, _, _, size = self.model.frame_buf_params
    # DMS warp reads only the Y plane. A host pointer is not a Metal buffer handle.
    self.host = np.full(size, 16, dtype=np.uint8)
    self.luma = self.host[:stride * self.height].reshape(self.height, stride)[:, :self.width]
    self.source = Tensor(self.host, device='NPY')._buffer()
    self.frame = Tensor.empty(size, dtype='uint8', device=self.model.DEV).realize()
    # Register this stable host address once so ModelState.run reuses the Metal
    # tensor instead of passing a NumPy pointer to Metal's Tensor.from_blob.
    self.model._blob_cache[self.host.ctypes.data] = self.frame
    self.calib = np.zeros(3, dtype=np.float32)
    self.dm = DriverMonitoring()
    self.frame_id = 0

  def step(self, frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    scale = min(self.width / width, self.height / height)
    cols, rows = round(width * scale), round(height * scale)
    self.luma.fill(16)
    cv2.resize(gray, (cols, rows), dst=self.luma[:rows, :cols])
    self.frame._buffer().copy_from(self.source)

    # Map the virtual driver's seat to the webcam center, preserving aspect ratio.
    w, h = DM_INPUT_SIZE
    k = max(cols / (0.5 * w), rows / (0.65 * h))
    transform = np.array([[k, 0, cols / 2 - k * w * 0.75],
                          [0, k, rows / 2 - k * h / 2],
                          [0, 0, 1]], dtype=np.float32)
    start = time.perf_counter()
    output, gpu_time = self.model.run(self.host, self.calib, transform)
    elapsed = time.perf_counter() - start
    pred = model.parse_model_output(model.slice_outputs(output, self.model.output_slices))
    pred['raw_pred'] = b''
    self.frame_id += 1
    ds = model.get_driverstate_packet(pred, self.frame_id, time.monotonic_ns(), elapsed, gpu_time).driverStateV2
    self.dm.run_step({'driverStateV2': ds}, demo=True)
    return ds.rightDriverData if self.dm.wheel_on_right else ds.leftDriverData


def preview(frame, data, dm, hz):
  view = cv2.flip(cv2.resize(frame, (800, round(800 * frame.shape[0] / frame.shape[1]))), 1)
  view = cv2.copyMakeBorder(view, 0, 155, 0, 0, cv2.BORDER_CONSTANT, value=(30, 25, 22))
  reasons = ', '.join(k for k, active in dm.distracted_types.items() if active)
  state = 'No face' if not dm.face_detected else 'Distracted: ' + reasons if dm.driver_distracted else 'Face detected'
  lines = [
    f'{state}   |   Alert {dm.alert_level}   |   {hz:.1f} Hz',
    f'Face {data.faceProb:.0%}     Blink L {data.leftBlinkProb:.0%}   R {data.rightBlinkProb:.0%}',
    f'Sleep {data.sleepProb:.0%}     Phone {data.phoneProb:.0%}     Awareness {dm.awareness:.0%}',
    'tinygrad / METAL     R reset     Q quit',
  ]
  for i, line in enumerate(lines):
    color = (80, 130, 255) if i == 0 and dm.alert_level else (225, 235, 240)
    cv2.putText(view, line, (20, len(view) - 120 + i * 34), cv2.FONT_HERSHEY_SIMPLEX, .68, color, 2, cv2.LINE_AA)
  return view


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--camera', type=int, default=0)
  args = parser.parse_args()
  demo = Demo()
  camera = cv2.VideoCapture(args.camera, cv2.CAP_AVFOUNDATION)
  try:
    if not camera.isOpened():
      raise SystemExit('Camera unavailable. Check macOS Camera permission or try --camera 1.')
    last = time.monotonic() - DT_DMON
    while True:
      ok, frame = camera.read()
      if not ok:
        raise SystemExit('No camera frame received.')
      now = time.monotonic()
      data = demo.step(frame)
      cv2.imshow(WINDOW, preview(frame, data, demo.dm, 1 / (now - last)))
      last = now
      key = cv2.waitKey(max(1, round(1000 * (DT_DMON - time.monotonic() + now)))) & 255
      if key in (27, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
        break
      if key == ord('r'):
        demo.dm = DriverMonitoring()
  finally:
    camera.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
  main()
