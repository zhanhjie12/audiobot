"""Validate Detection2DArray conversion without loading/downloading model weights."""
import time
from types import SimpleNamespace
import pytest
cv2=pytest.importorskip('cv2')
np=pytest.importorskip('numpy')
pytest.importorskip('rclpy')
from sensor_msgs.msg import CompressedImage
from sensors.detector_node import Detector


@pytest.mark.parametrize("threshold", [.6, .45])
def test_detector_preserves_input_stamp_and_outputs_vision_msgs(threshold):
    detector=object.__new__(Detector)
    stamp=int(time.time())
    msg=CompressedImage();msg.header.stamp.sec=stamp;msg.header.frame_id='camera_optical_frame'
    _,jpg=cv2.imencode('.jpg',np.zeros((480,640,3),dtype=np.uint8));msg.data=jpg.tobytes()
    outputs=[]
    detector.latest=msg;detector.last_stamp=None;detector.conf=threshold
    detector.pub=SimpleNamespace(publish=outputs.append)
    detector.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=stamp*10**9))
    box=SimpleNamespace(xyxy=[[10,20,110,220]],cls=[39],conf=[.9])
    def predict(*args, **kwargs):
        assert kwargs['conf'] == threshold
        return [SimpleNamespace(boxes=[box])]
    detector.model=SimpleNamespace(predict=predict)
    detector.detect()
    assert len(outputs)==1
    assert outputs[0].header==msg.header
    det=outputs[0].detections[0]
    assert det.bbox.center.position.x==60 and det.bbox.center.position.y==120
    assert det.results[0].hypothesis.class_id=='39'
    assert det.results[0].hypothesis.score==.9
    detector.detect();assert len(outputs)==1  # repeated old frame not republished


@pytest.mark.parametrize("confidence,accepted", [(.449, False), (.45, True), (.484, True), (.59, True)])
def test_exhibit_photo_confirmation_accepts_45_percent_but_rejects_lower(confidence, accepted):
    from pathlib import Path
    import yaml
    from brain.ros_robot import RosRobot
    robot = object.__new__(RosRobot)
    robot.cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'brain/config_exhibit.yaml').read_text())
    assert robot.cfg['brain']['detector_min_conf'] == .45
    robot._visual_sample = lambda: (100., 100., b'matched-camera-frame', ({'cls':'cup','conf':confidence},))
    assert bool(robot._visual_observation('cup', 99.)) is accepted
    assert robot._visual_observation('cup', 100.) is None  # Old frame still cannot confirm a new photo.


@pytest.mark.parametrize("invalid", [None, "stale", "unmatched_image", "bad_bbox", "wrong_frame", "low_confidence"])
def test_photo_detection_requires_fresh_matching_image_but_not_range_calibration(invalid):
    from brain.ros_robot import RosRobot
    from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
    robot = object.__new__(RosRobot)
    now = time.time()
    stamp = now - 3 if invalid == "stale" else now
    msg = Detection2DArray()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp-int(stamp))*1e9)
    msg.header.frame_id = "laser" if invalid == "wrong_frame" else "camera_optical_frame"
    det = Detection2D()
    det.bbox.center.position.x, det.bbox.center.position.y = 320., 240.
    det.bbox.size_x, det.bbox.size_y = (1000. if invalid == "bad_bbox" else 80.), 120.
    result = ObjectHypothesisWithPose()
    result.hypothesis.class_id = "41"
    result.hypothesis.score = .2 if invalid == "low_confidence" else .9
    det.results = [result]
    msg.detections = [det]
    _, jpg = cv2.imencode('.jpg', np.zeros((480,640,3),dtype=np.uint8))
    source_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
    robot._images = [(source_stamp - (.1 if invalid == "unmatched_image" else 0), jpg.tobytes())]
    robot._visual_frame = None
    robot.real = {"vision_calibrated": False, "class_names": {"41": "cup"}}
    robot.cfg = {"brain": {"detector_min_conf": .6}}
    robot._fresh = lambda *_: True
    robot.get_clock = lambda: SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(now*1e9)))
    robot._on_det(msg)
    observation = robot._visual_observation("cup", now - 1)
    assert bool(observation) == (invalid is None)
    assert robot._dets == []  # A photo detection must never masquerade as a ranged map landmark.
    if observation:
        assert observation["jpg"] == jpg.tobytes()
        assert observation["detection"]["bbox"]["cx"] == 320.
