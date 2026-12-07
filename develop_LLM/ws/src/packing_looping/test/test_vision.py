"""화면용 인식 보기 (2026-12-01): 검출 그림 · BASE 포인트클라우드 · 화면 서버 카메라/클라우드 API."""
import json
import math
import os
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from packing_looping.hw.camera_scan import Detection
from packing_looping.hw.config import load_config
from packing_looping.hw.vision_refine import CameraIntrinsics, VisionConfig
from packing_looping.vision.cloud import pack, scene_cloud, unpack
from packing_looping.vision.overlay import draw, encode_jpeg, status_of

CFG = os.path.join(os.path.dirname(__file__), "..", "config", "robot.yaml")


def det(name, conf, box, shape=(480, 640)):
    m = np.zeros(shape, bool)
    x1, y1, x2, y2 = box
    m[y1:y2, x1:x2] = True
    return Detection(name, conf, m, (float(x1), float(y1), float(x2), float(y2)))


def test_status_matches_tracker_rules():
    assert status_of(det("a", 0.9, (100, 100, 200, 200)), (480, 640), 0.6, 10) == (True, "인식")
    assert status_of(det("a", 0.4, (100, 100, 200, 200)), (480, 640), 0.6, 10)[1] == "점수 낮음"
    assert status_of(det("a", 0.9, (500, 400, 639, 479)), (480, 640), 0.6, 10)[1] == "가장자리"


def test_overlay_draws_and_encodes_jpeg():
    bgr = np.full((480, 640, 3), 128, np.uint8)
    out = draw(bgr, [det("peppero_almond", 0.9, (100, 100, 200, 200)), det("OREO_original", 0.88, (560, 400, 640, 480))],
               alias={"peppero_almond": "pepero_almond"}, header="2 det")
    assert out.shape == bgr.shape and not np.array_equal(out, bgr)
    jpg = encode_jpeg(np.zeros((720, 1280, 3), np.uint8))
    assert jpg[:2] == b"\xff\xd8"
    import cv2
    assert cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR).shape[1] == 640   # 넓으면 줄임


def test_cloud_points_land_on_table_and_object_in_base_frame():
    """손끝을 (500, 0, z) 에 두고 아래를 볼 때: 평평한 깊이 → 점들이 한 높이, 상자 영역 점은 검출 번호를 가짐."""
    vcfg = VisionConfig.from_config(load_config(CFG))
    ci = CameraIntrinsics(600.0, 600.0, 320.0, 240.0)
    posx = [500.0, 0.0, 300.0, 0.0, 180.0, 0.0]
    depth = np.full((480, 640), 400, np.uint16)
    depth[200:280, 280:360] = 350                       # 50 mm 솟은 물건
    raw = [det("OREO_original", 0.9, (280, 200, 360, 280))]
    pts, col, lab = scene_cloud(depth, np.zeros((480, 640, 3), np.uint8), ci, posx, vcfg, raw, stride=4,
                                max_points=100000, z_band=(-1000.0, 1000.0))
    assert len(pts) == (480 // 4) * (640 // 4)
    floor = pts[lab < 0][:, 2]
    obj = pts[lab == 0][:, 2]
    assert np.ptp(floor) < 15.0                         # 평면 (카메라가 거의 아래를 봄)
    assert np.median(obj) - np.median(floor) == pytest.approx(50.0, abs=5.0)
    assert len(obj) == (80 // 4) * (80 // 4)
    few, _, flab = scene_cloud(depth, None, ci, posx, vcfg, raw, stride=4, max_points=1000, z_band=(-1000.0, 1000.0))
    assert len(few) == 1000 and (flab == 0).sum() == len(obj)   # 줄여도 검출 점은 다 남음


def test_cloud_downsample_keeps_object_points_and_roundtrips():
    pts = np.c_[np.arange(10000.0), np.zeros(10000), np.full(10000, 40.0)]
    col = np.full((10000, 3), 7, np.uint8)
    lab = np.full(10000, -1, np.int8)
    lab[:300] = 2
    p = pack(1.5, pts[:5], col[:5], lab[:5], [{"name": "a", "conf": 0.9, "ok": True}], 34.5, [1, 2, 3, 0, 0, 0])
    a = unpack(p)
    assert p["n"] == 5 and list(a["x"]) == [0, 1, 2, 3, 4] and list(a["l"]) == [2] * 5 and p["tcp"] == [1.0, 2.0, 3.0]
    assert json.loads(json.dumps(p)) == p


class Api:
    def __init__(self, app):
        import socket
        import threading

        import uvicorn
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        self.port = s.getsockname()[1]
        s.close()
        self.server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=self.port, log_level="error"))
        threading.Thread(target=self.server.run, daemon=True).start()
        end = time.monotonic() + 5
        while not self.server.started and time.monotonic() < end:
            time.sleep(0.02)

    def get(self, path):
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=3) as r:
                return r.status, r.headers.get("Content-Type"), r.read()
        except urllib.error.HTTPError as e:
            return e.code, None, e.read()


def test_ui_serves_camera_and_cloud_from_feed():
    pytest.importorskip("uvicorn")
    from packing_looping.ui.server import create_app
    from packing_looping.ui.view import LoopView
    from packing_looping.ui.vision import VisionFeed
    feed = VisionFeed()
    api = Api(create_app(LoopView(), lambda *a: None, feed=feed))
    try:
        assert api.get("/api/camera.jpg")[0] == 404 and api.get("/api/cloud")[0] == 404
        assert json.loads(api.get("/api/vision")[2]) == {"image": False, "image_age_s": None, "cloud": False,
                                                          "cloud_age_s": None}
        jpg = encode_jpeg(np.zeros((48, 64, 3), np.uint8))
        feed.on_image(jpg)
        feed.on_cloud(json.dumps(pack(0.0, np.zeros((1, 3)), np.zeros((1, 3), np.uint8), np.zeros(1, np.int8), [],
                                      34.5, [0, 0, 0])))
        st, ct, body = api.get("/api/camera.jpg")
        assert st == 200 and ct == "image/jpeg" and body == jpg
        st, _, body = api.get("/api/cloud")
        assert st == 200 and json.loads(body)["n"] == 1
        # MJPEG: 첫 조각만 읽고 끊음
        with urllib.request.urlopen(f"http://127.0.0.1:{api.port}/api/camera.mjpg", timeout=3) as r:
            assert r.headers.get("Content-Type").startswith("multipart/x-mixed-replace")
            head = r.read(len(b"--frame\r\nContent-Type: image/jpeg\r\n"))
            assert head.startswith(b"--frame")
        st, _, html = api.get("/")
        assert b"camImg" in html and b"cloudCv" in html and b"vision.js" in html
        assert api.get("/static/vision.js")[0] == 200
    finally:
        api.server.should_exit = True
