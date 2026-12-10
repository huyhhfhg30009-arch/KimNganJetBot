# -*- coding: utf-8 -*-
"""
apriltag_jetbot.py — MỘT MODULE DUY NHẤT cho toàn bộ chuỗi AprilTag (CMU11-JETBOT)
================================================================================
Nguồn: thư mục AprilTag trong CMU11-JETBOT trên Drive
  - Tiết 25: setup_camera
  - Tiết 26-27: camera_calibration
  - Tiết 28: apriltag_perception
  - Tiết 29-30: apriltag_navigation
  - Tiết 31-34: apriltag_maze_challenge
  - Phieu_Tong_Ket_Thuc_Hanh_CuoiHK.docx (mẫu báo cáo, không có code)

Phần cứng (theo notebook gốc):
  - JetBot Waveshare, Jetson Nano 4GB, camera CSI IMX219, 640 x 480
  - Cài 1 lần trên JetBot:  pip3 install apriltag
  - BẮT BUỘC reboot JetBot trước khi chạy, nếu không sẽ lỗi
    RuntimeError: Could not initialize camera (nvargus-daemon).
  - Camera CSI chỉ 1 notebook / 1 tiến trình dùng tại 1 thời điểm.
    Kernel cũ còn giữ camera -> OSError: Device or resource busy: '/dev/video0'
    -> Kernel > Shut Down All Kernels rồi chạy lại.

CHẠY TỪNG PHẦN HAY CHẠY MỘT LƯỢT? — Cả hai, nhưng đúng thứ tự:
  1. CHẠY TỪNG PHẦN TRƯỚC, ĐỂ LẤY THÔNG SỐ (chỉ làm 1 lần / khi cần tune):
     - GĐ 1: setup_camera() — chỉ để biết camera sống hay không.
     - GĐ 2: CameraCalibrator().start_live_view() — chụp 10-15 frame ô cờ,
       bấm Hoàn thành -> ra camera_calibration.json (fx, fy, cx, cy,
       dist, RMS). Xong GĐ 2 thì DỪNG camera rồi mới sang GĐ 3.
     - GĐ 3: AprilTagPerception.start_live_view() — kiểm tra tag có detect
       được không, TAG_SIZE_M 0.15 m có đúng không, pose có nhảy không.
     - GĐ 4: Navigator.scan/approach tag 1 — tune turn_speed,
       forward_speed, center_margin, desired_z_m cho đến khi dừng ổn.
     - GĐ 5: MazeRunner.run_maze() — chỉ chạy khi GĐ 2-4 đã ổn.
  2. CHẠY MỘT LƯỢT SAU (khi đã có thông số): run_all("maze") hoặc
     run_all("single", target_tag_id=1). Hàm này KHÔNG hiệu chỉnh lại,
     mà đọc camera_calibration.json đã lưu, mở ĐÚNG 1 camera duy nhất,
     dùng CHUNG 1 TagState cho cả perception + navigation + maze,
     rồi dọn dẹp camera/robot khi xong. Chạy một lượt mà chưa có file
     hiệu chỉnh thật (hoặc file vẫn là mặc định fx=620) thì hàm sẽ
     DỪNG LẠI và báo phải chạy GĐ 2 trước — không tự bịa thông số.
  3. Vì sao không gộp hết vào 1 lần chạy ngay từ đầu?
     - Hiệu chỉnh cần NGƯỜI cầm bảng ô cờ chụp từng góc — không tự động được.
     - Camera CSI chỉ 1 tiến trình dùng tại 1 thời điểm: mỗi giai đoạn
       mở camera riêng mà không dừng cái trước sẽ lỗi Device busy.
       Vì vậy các hàm start_live_view() đều nhận camera=... để TÁI DÙNG
       camera đã mở, và run_all() chỉ mở 1 lần duy nhất.
     - Navigation là vòng lặp chặn (blocking) đọc TagState, trong khi
       perception cập nhật TagState bằng callback camera.observe().
       Hai bên PHẢI chia sẻ đúng 1 đối tượng TagState (sửa tại chỗ,
       không tạo mới) thì robot mới thấy tag mới — xem TagState.update().

Cách dùng trên JetBot (trong JupyterLab):
    from apriltag_jetbot import *
    # Lần đầu / khi cần lấy thông số: chạy từng giai đoạn 1 -> 5 như trên.
    # Khi đã có thông số: run_all("maze")   # hoặc run_all("single", 1)

Chạy từ terminal (chỉ kiểm tra bảng / tham số, không cần camera):
    python3 apriltag_jetbot.py --list-tags
    python3 apriltag_jetbot.py --list-waypoints
    python3 apriltag_jetbot.py --stage maze --dry-run

Trên máy tính thường (không có JetBot / cv2 / apriltag), module vẫn import
được để đọc, kiểm tra cú pháp và xem bảng. Các hàm cần phần cứng sẽ báo
rõ thiếu thư viện nào thay vì crash lúc import.
"""

from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# Import có điều kiện — JetBot có đủ, máy tính thường có thể thiếu.
# Không import cứng ở top-level để `import apriltag_jetbot` không chết trên PC.
# ---------------------------------------------------------------------------
try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None  # type: ignore

try:
    import cv2
except ImportError:
    cv2 = None  # type: ignore

try:
    import apriltag
except ImportError:
    apriltag = None  # type: ignore

try:
    from jetbot import Camera, Robot
except ImportError:
    Camera = None  # type: ignore
    Robot = None  # type: ignore


def _need(name: str, module: Any) -> Any:
    """Báo lỗi rõ ràng khi một hàm cần thư viện/phần cứng chưa có."""
    if module is None:
        raise RuntimeError(
            f"Thiếu '{name}': chạy trên JetBot (đã cài {name}) "
            f"hoặc cài bằng pip3 install {name}."
        )
    return module


# ===========================================================================
# 0. HẰNG SỐ CHUNG — dùng cho mọi giai đoạn
# ===========================================================================

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS_CALIBRATION = 10          # Tiết 26-27 dùng fps=10 khi hiệu chỉnh

TAG_FAMILY = "tag36h11"              # Họ tag dùng trong toàn bộ chuỗi bài
TAG_SIZE_M = 0.15                    # Cạnh tag in thật (m) — ĐO LẠI tag của bạn
                                     # và sửa số này nếu in khác 15 cm.

CALIBRATION_FILE = "camera_calibration.json"

# Mặc định khi chưa hiệu chỉnh (Tiết 26-27 tạo file này nếu chưa có).
# Chỉ là giá trị khởi điểm — đo xong phải thay bằng số hiệu chỉnh thật.
DEFAULT_CALIBRATION = {
    "fx": 620.0, "fy": 620.0,        # tiêu cự theo pixel
    "cx": 320.0, "cy": 240.0,        # tâm ảnh (640/2, 480/2)
    "dist_coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
    "rms_error": 0.0,
}

# Bảng ô cờ hiệu chỉnh (Tiết 26-27):
#   Bảng 9x7 ô -> số góc trong CHECKERBOARD = (10, 7) theo code gốc.
#   (ghi chú trong notebook gốc: "bang 9x7 o -> CHECKERBOARD = (8, 6)"
#    là dòng chú thích cũ, code thực chạy dùng (10, 7) — giữ theo code.)
CHECKERBOARD = (10, 7)
CALIBRATION_MIN_FRAMES = 5           # ít nhất 5 frame mới được bấm Hoàn thành
CALIBRATION_RECOMMENDED_FRAMES = 15  # khuyến nghị 10-15 vị trí/góc khác nhau


# ===========================================================================
# BẢNG APRILTAG — bảng chính của cả chuỗi bài
# ===========================================================================
# Mỗi tag là 1 "biển chỉ đường": robot đọc ID là biết mình đang ở đâu,
# phải làm gì tiếp. In tag họ tag36h11, cạnh 15 cm, dán đúng vị trí.
#
# | ID | Vai trò trong mê cung      | Vị trí dán (theo sơ đồ gốc) | Hướng scan tới |
# |----|--------------------------|-----------------------------|----------------|
# |  0 | Waypoint 1 — bắt đầu     | Trên giữa                   | left           |
# |  1 | Waypoint 2               | Phải                        | right          |
# |  2 | Waypoint 3               | Dưới giữa                   | left           |
# |  3 | Waypoint 4 — ĐÍCH        | Trái                        | left           |
#
# Sơ đồ mê cung (Tiết 31-34):
#   [START] -> TAG 0 -> TAG 1 -> TAG 2 -> TAG 3 [FINISH]
#   TAG 0 (trên giữa) -> TAG 1 (phải) -> TAG 2 (dưới giữa) -> TAG 3 (trái - đích)
#
# Cách in tag: tạo ảnh tag36h11 id 0..3 (ví dụ bằng bộ ảnh mẫu AprilTag
# hoặc https://github.com/AprilRobotics/apriltag-imgs), in đen-trắng,
# đo lại cạnh sau khi in và sửa TAG_SIZE_M cho khớp (mặc định 0.15 m).
# Tag càng to / càng gần thì detect càng ổn định; giữ tag phẳng, đủ sáng,
# không bóng, không cong.

@dataclass
class AprilTagInfo:
    """Một dòng trong bảng AprilTag."""
    tag_id: int
    role: str                    # vai trò: waypoint / đích / mục tiêu đơn
    position: str                # vị trí dán trong mê cung
    direction: str = "left"      # hướng scan_for_tag() để tìm tag này
    desired_z_m: float = 0.40    # khoảng cách dừng trước tag (m)
    forward_speed: float = 0.20  # tốc độ tiến khi approach (0.0-1.0)
    turn_speed_scan: float = 0.06  # tốc độ xoay khi scan (0.0-1.0)
    approach_turn: float = 0.04    # tốc độ căn chỉnh khi approach
    center_margin: float = 0.10    # lệch ngang cho phép (m)
    stop_tolerance: float = 0.05   # sai số dừng cho phép (m)
    scan_timeout: float = 30.0
    approach_timeout: float = 30.0
    pause_after: float = 0.8       # nghỉ giữa các bước (giây)


# BẢNG APRILTAG — 4 tag của mê cung, tham số y hệt WAYPOINTS gốc Tiết 31-34.
# Tag 3 là đích nên dừng gần hơn (0.30 m), đi chậm hơn (0.15),
# căn giữa chặt hơn (center_margin 0.08, stop_tolerance 0.04).
APRILTAG_TABLE: List[AprilTagInfo] = [
    AprilTagInfo(tag_id=0, role="Waypoint 1 — bắt đầu", position="Trên giữa",
                 direction="left", desired_z_m=0.40, forward_speed=0.20,
                 turn_speed_scan=0.06, approach_turn=0.04,
                 center_margin=0.10, stop_tolerance=0.05, pause_after=0.8),
    AprilTagInfo(tag_id=1, role="Waypoint 2", position="Phải",
                 direction="right", desired_z_m=0.40, forward_speed=0.20,
                 turn_speed_scan=0.06, approach_turn=0.04,
                 center_margin=0.10, stop_tolerance=0.05, pause_after=0.8),
    AprilTagInfo(tag_id=2, role="Waypoint 3", position="Dưới giữa",
                 direction="left", desired_z_m=0.40, forward_speed=0.20,
                 turn_speed_scan=0.06, approach_turn=0.04,
                 center_margin=0.10, stop_tolerance=0.05, pause_after=0.8),
    AprilTagInfo(tag_id=3, role="Waypoint 4 — ĐÍCH", position="Trái",
                 direction="left", desired_z_m=0.30, forward_speed=0.15,
                 turn_speed_scan=0.06, approach_turn=0.04,
                 center_margin=0.08, stop_tolerance=0.04, pause_after=0.0),
]

# Waypoint dùng cho bài điều hướng đơn (Tiết 29-30): chỉ 1 tag mục tiêu.
# Mặc định trong notebook gốc là tag 1, dừng ở 0.30 m.
SINGLE_TARGET_TAG_ID = 1
SINGLE_TARGET_DESIRED_Z_M = 0.30


def get_tag_info(tag_id: int) -> AprilTagInfo:
    """Tra 1 dòng trong bảng AprilTag theo ID. Không có -> ValueError."""
    for t in APRILTAG_TABLE:
        if t.tag_id == tag_id:
            return t
    raise ValueError(f"Không có tag {tag_id} trong bảng AprilTag (chỉ có 0-3).")


def print_apriltag_table() -> None:
    """In bảng AprilTag ra console (dùng để kiểm tra / dán vào báo cáo)."""
    print("BẢNG APRILTAG — họ tag36h11, cạnh 0.15 m")
    print("ID | Vai trò              | Vị trí     | Scan  | Dừng (m) | Tốc độ tiến")
    print("---+----------------------+------------+-------+----------+------------")
    for t in APRILTAG_TABLE:
        print(f"{t.tag_id:>2} | {t.role:<20} | {t.position:<10} | "
              f"{t.direction:<5} | {t.desired_z_m:.2f}     | {t.forward_speed:.2f}")


# ===========================================================================
# DỮ LIỆU DÙNG CHUNG: hiệu chỉnh camera + trạng thái tag
# ===========================================================================

@dataclass
class CameraCalibration:
    """Tham số hiệu chỉnh camera, đọc từ camera_calibration.json."""
    fx: float = 620.0
    fy: float = 620.0
    cx: float = 320.0
    cy: float = 240.0
    dist_coeffs: List[float] = field(default_factory=lambda: [0.0] * 5)
    rms_error: float = 0.0

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "CameraCalibration":
        return cls(fx=d["fx"], fy=d["fy"], cx=d["cx"], cy=d["cy"],
                   dist_coeffs=list(d.get("dist_coeffs", [0.0] * 5)),
                   rms_error=float(d.get("rms_error", 0.0)))

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def camera_matrix(self):
        """Ma trận nội tại K 3x3. Cần numpy."""
        _need("numpy", np)
        return np.array([[self.fx, 0, self.cx],
                         [0, self.fy, self.cy],
                         [0, 0, 1]], dtype=np.float32)


def ensure_default_calibration(path: str = CALIBRATION_FILE) -> CameraCalibration:
    """Tiết 26-27, cell đầu: chưa có file thì tạo file mặc định rồi mới làm tiếp."""
    if not os.path.exists(path):
        print(f"Chưa có {path} — đang tạo file mặc định.")
        with open(path, "w") as f:
            json.dump(DEFAULT_CALIBRATION, f, indent=4)
    return load_calibration(path)


def load_calibration(path: str = CALIBRATION_FILE) -> CameraCalibration:
    """Đọc camera_calibration.json (dùng chung cho Tiết 28, 29-30, 31-34)."""
    with open(path) as f:
        calib = CameraCalibration.from_dict(json.load(f))
    print(f"Đã tải thông số camera: fx={calib.fx:.1f} fy={calib.fy:.1f} "
          f"cx={calib.cx:.1f} cy={calib.cy:.1f} RMS={calib.rms_error:.4f} px")
    return calib


def save_calibration(calib: CameraCalibration, path: str = CALIBRATION_FILE) -> None:
    with open(path, "w") as f:
        json.dump(calib.to_dict(), f, indent=4)
    print(f"Đã lưu hiệu chỉnh vào {path} (RMS {calib.rms_error:.4f} px).")


@dataclass
class TagState:
    """Trạng thái tag mới nhất — cầu nối giữa perception và navigation.

    seen: có thấy tag không; tag_id: ID tag đang thấy (lớn nhất trong khung);
    center_x: hoành độ tâm tag (pixel); x_m / y_m / z_m: vị trí tag (m)
    trong hệ tọa độ camera — z là khoảng cách tiến tới, x là lệch ngang.

    QUAN TRỌNG — không được gán `tag_state = TagState(...)` mới trong
    process_frame(): Navigator giữ THAM CHIẾU tới đúng đối tượng này,
    gán mới sẽ làm Navigator mãi đọc đối tượng cũ (không bao giờ thấy tag).
    Luôn dùng update() để SỬA TẠI CHỖ các trường của cùng 1 đối tượng.
    """
    seen: bool = False
    tag_id: int = -1
    center_x: float = 0.0
    x_m: float = 0.0
    y_m: float = 0.0
    z_m: float = 0.0

    def update(self, seen: bool, tag_id: int = -1, center_x: float = 0.0,
               x_m: float = 0.0, y_m: float = 0.0, z_m: float = 0.0) -> None:
        """Sửa tại chỗ — giữ nguyên id() để Navigator vẫn đọc được."""
        self.seen = seen
        self.tag_id = tag_id
        self.center_x = center_x
        self.x_m = x_m
        self.y_m = y_m
        self.z_m = z_m

    def clear(self) -> None:
        self.update(False, -1, 0.0, 0.0, 0.0, 0.0)


def require_real_calibration(path: str = CALIBRATION_FILE) -> CameraCalibration:
    """Chặn chạy một lượt khi chưa có thông số hiệu chỉnh thật.

    Chỉ cho qua khi file tồn tại VÀ khác bộ mặc định (fx=620, RMS=0).
    File mặc định chỉ là số khởi điểm, chưa đo — dùng nó để tính khoảng
    cách thì pose sẽ sai. Chưa đạt -> báo rõ phải chạy GĐ 2 trước.
    """
    if not os.path.exists(path):
        raise RuntimeError(
            f"Chưa có {path}. Chạy TỪNG PHẦN trước: Giai đoạn 2 "
            "(CameraCalibrator) để hiệu chỉnh camera rồi mới chạy một lượt.")
    calib = load_calibration(path)
    if calib.rms_error == 0.0 and (calib.fx, calib.fy, calib.cx, calib.cy) == (
            DEFAULT_CALIBRATION["fx"], DEFAULT_CALIBRATION["fy"],
            DEFAULT_CALIBRATION["cx"], DEFAULT_CALIBRATION["cy"]):
        raise RuntimeError(
            f"{path} vẫn là số mặc định (fx=620, RMS=0), chưa hiệu chỉnh thật. "
            "Chạy Giai đoạn 2 (CameraCalibrator) để đo rồi mới chạy một lượt.")
    return calib


def get_shared_camera(width: int = CAMERA_WIDTH, height: int = CAMERA_HEIGHT,
                      fps: Optional[int] = None):
    """Lấy camera DÙNG CHUNG cho cả buổi chạy — chỉ mở 1 lần duy nhất.

    JetBot Camera là singleton: gọi Camera.instance() lần 2 sẽ trả về
    đúng instance cũ (nếu còn sống). Hàm này tận dụng điều đó thay vì
    mở camera mới ở mỗi giai đoạn — tránh lỗi Device busy khi chạy
    một lượt. Giữa các lần chạy TỪNG PHẦN thì gọi stop_camera() để
    giải phóng rồi lần sau mở lại.
    """
    _need("jetbot", Camera)
    kwargs: Dict[str, Any] = {"width": width, "height": height}
    if fps is not None:
        kwargs["fps"] = fps
    return Camera.instance(**kwargs)


# ===========================================================================
# GIAI ĐOẠN 1 — TIẾT 25: CẤU HÌNH MÔI TRƯỜNG & TEST CAMERA
# ===========================================================================
# Mục tiêu: cài thư viện, mở camera CSI, xem được live feed.
# Lỗi thường gặp (bảng trong notebook gốc):
#   RuntimeError: Could not initialize camera -> JetBot chưa reboot.
#   OSError: Device or resource busy        -> kernel cũ còn giữ camera.
#   ModuleNotFoundError: apriltag           -> pip3 install apriltag
#   Widget không hiển thị ảnh               -> Kernel > Restart, chạy lại từ Cell 1.

def reset_camera_instance() -> None:
    """Chỉ chạy KHI camera lỗi do cache lần trước (không phải chạy mỗi lần).

    Dùng khi: cell mở camera báo lỗi, kernel crash rồi restart, hoặc chạy
    lại từ đầu mà không reboot. Lần đầu sau reboot thì KHÔNG cần chạy.
    """
    _need("jetbot", Camera)
    if Camera._instance is not None:
        Camera._instance.stop()
        Camera._instance = None
    print("Camera instance cleared")


def setup_camera(width: int = CAMERA_WIDTH, height: int = CAMERA_HEIGHT):
    """Mở camera CSI IMX219 và trả về (camera, image_widget, camera_link).

    Hiển thị live feed 640x480 trong JupyterLab qua ipywidgets.
    Dọn dẹp sau khi xong: gọi stop_camera(camera, camera_link).
    """
    _need("jetbot", Camera)
    _need("cv2", cv2)
    import ipywidgets as widgets
    import traitlets
    from IPython.display import display

    # Tái dùng camera đã mở (nếu có) thay vì mở cái mới — xem get_shared_camera().
    camera = get_shared_camera(width=width, height=height)
    image_widget = widgets.Image(format="jpeg", width=width, height=height)

    def transform(frame):
        _, jpeg = cv2.imencode(".jpg", frame)
        return bytes(jpeg)

    camera_link = traitlets.dlink((camera, "value"), (image_widget, "value"),
                                  transform=transform)
    display(image_widget)
    print("Camera đang chạy! Đưa tay / AprilTag vào trước camera để kiểm tra.")
    return camera, image_widget, camera_link


def stop_camera(camera=None, camera_link=None) -> None:
    """Luôn chạy trước khi đóng notebook để giải phóng camera."""
    for fn in (lambda: camera.unobserve_all(),
               lambda: camera_link.unlink(),
               lambda: camera.stop()):
        try:
            fn()
        except Exception:
            pass
    print("Camera đã đóng an toàn.")


def release_camera(camera=None) -> None:
    """Dọn sạch camera giữa 2 giai đoạn chạy từng phần (cho học sinh mới).

    Khác stop_camera(): hàm này còn gỡ hẳn instance singleton của JetBot
    (Camera._instance = None) và chờ 2 giây cho GStreamer nhả phần cứng,
    để giai đoạn sau mở camera lại từ đầu mà không bị 'Device busy'.
    Dùng ở cell Dọn dẹp cuối mỗi giai đoạn 1-3. Giai đoạn 4-5 thì
    KHÔNG gọi giữa chừng — camera phải mở suốt lúc robot đang chạy.
    """
    _need("jetbot", Camera)
    cam = camera if camera is not None else Camera._instance
    for fn in (lambda: cam.unobserve_all() if cam is not None else None,
               lambda: cam.stop() if cam is not None else None):
        try:
            fn()
        except Exception:
            pass
    Camera._instance = None
    time.sleep(2)  # chờ GStreamer release hardware (theo notebook mê cung gốc)
    print("Đã nhả camera xong — giai đoạn sau mở lại được.")


# ===========================================================================
# GIAI ĐOẠN 2 — TIẾT 26-27: HIỆU CHỈNH CAMERA (CAMERA CALIBRATION)
# ===========================================================================
# Mục tiêu: đo độ méo ống kính bằng bảng ô cờ, tạo camera_calibration.json
# để các giai đoạn sau tính khoảng cách tag chính xác hơn.
# Cách làm: đặt bảng ô cờ trước camera, chụp 10-15 vị trí/góc khác nhau,
# bấm "Hoàn Thành" -> cv2.calibrateCamera -> lưu fx, fy, cx, cy, dist, RMS.
# Chạy lại hiệu chỉnh nếu thay ống kính hoặc vị trí gắn camera.

class CameraCalibrator:
    """Thu thập frame ô cờ và tính hiệu chỉnh. Dùng trong JupyterLab.

    Ví dụ:
        cal = CameraCalibrator()
        cal.start_live_view()          # hiện video + 3 nút Chụp / Hoàn thành / Reset
        # ... bấm "Chụp Frame" 10-15 lần ở các góc khác nhau ...
        # ... bấm "Hoàn Thành Hiệu Chỉnh" -> lưu camera_calibration.json ...
        cal.stop()
    """

    def __init__(self, calib_path: str = CALIBRATION_FILE,
                 checkerboard: Tuple[int, int] = CHECKERBOARD):
        _need("cv2", cv2)
        _need("numpy", np)
        self.calib_path = calib_path
        self.checkerboard = checkerboard
        self.criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                         30, 0.001)
        # Tọa độ 3D các góc ô cờ trên mặt phẳng Z=0.
        self.objp = np.zeros((checkerboard[0] * checkerboard[1], 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:checkerboard[0],
                                    0:checkerboard[1]].T.reshape(-1, 2)
        self.objpoints: List[Any] = []
        self.imgpoints: List[Any] = []
        self.last_gray_shape = None
        self.camera = None

    # -- thu thập 1 frame (nút "Chụp Frame") ------------------------------
    def capture_frame(self, frame) -> bool:
        """Thử tìm ô cờ trong 1 frame. Tìm thấy -> lưu điểm, trả True."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, self.checkerboard, None)
        if not ret:
            return False
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                    self.criteria)
        self.objpoints.append(self.objp.copy())
        self.imgpoints.append(corners2)
        self.last_gray_shape = gray.shape
        return True

    # -- tính hiệu chỉnh (nút "Hoàn Thành Hiệu Chỉnh") ---------------------
    def finish(self) -> CameraCalibration:
        """Cần ít nhất 5 frame. Trả về và lưu CameraCalibration."""
        n = len(self.objpoints)
        if n < CALIBRATION_MIN_FRAMES:
            raise RuntimeError(f"Chỉ có {n} frame, cần ít nhất "
                               f"{CALIBRATION_MIN_FRAMES} frame.")
        h, w = self.last_gray_shape
        rms, K, dist_c, _rvecs, _tvecs = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, (w, h), None, None)
        calib = CameraCalibration(
            fx=float(K[0, 0]), fy=float(K[1, 1]),
            cx=float(K[0, 2]), cy=float(K[1, 2]),
            dist_coeffs=dist_c.ravel().tolist(), rms_error=float(rms))
        save_calibration(calib, self.calib_path)
        print(f"Ma trận camera K:\n{K}")
        print(f"Hệ số méo hình: {dist_c.ravel()}")
        print(f"RMS reprojection error: {rms:.4f} px")
        return calib

    def reset(self) -> None:
        self.objpoints.clear()
        self.imgpoints.clear()
        print("Đã reset. Số frame đã chụp: 0")

    # -- giao diện Jupyter (live view + 3 nút, y hệt notebook gốc) ---------
    def start_live_view(self, camera=None):
        """Mở camera + widget. Chỉ chạy trong JupyterLab trên JetBot.

        camera: tái dùng camera đã mở ở GĐ 1 (nếu có) thay vì mở mới.
        Không truyền thì lấy camera dùng chung qua get_shared_camera().
        """
        _need("jetbot", Camera)
        import ipywidgets as widgets
        from IPython.display import display

        self.camera = camera if camera is not None else get_shared_camera(
            width=CAMERA_WIDTH, height=CAMERA_HEIGHT,
            fps=CAMERA_FPS_CALIBRATION)
        image_widget = widgets.Image(format="jpeg", width=640, height=480)
        status_widget = widgets.HTML(
            value="<b>Trạng thái:</b> Sẵn sàng. Số frame đã chụp: 0")
        capture_btn = widgets.Button(description="📷 Chụp Frame",
                                     button_style="primary")
        finish_btn = widgets.Button(description="✅ Hoàn Thành Hiệu Chỉnh",
                                    button_style="success")
        reset_btn = widgets.Button(description="🔄 Reset",
                                   button_style="warning")
        display(widgets.VBox([image_widget, status_widget,
                              widgets.HBox([capture_btn, finish_btn,
                                            reset_btn])]))

        def live_update(change):
            frame = change["new"]
            img = frame.copy() if isinstance(frame, np.ndarray) else \
                cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(
                gray, self.checkerboard, None)
            if ret:
                cv2.drawChessboardCorners(img, self.checkerboard, corners, ret)
            _, jpeg = cv2.imencode(".jpg", img)
            image_widget.value = jpeg.tobytes()

        def on_capture(_b):
            ok = self.capture_frame(self.camera.value)
            n = len(self.objpoints)
            status_widget.value = (
                f"<b style='color:green'>✅ Đã chụp frame {n}!</b> "
                f"({n}/{CALIBRATION_RECOMMENDED_FRAMES} khuyến nghị)"
                if ok else
                "<b style='color:red'>❌ Không tìm thấy checkerboard.</b> "
                "Thử điều chỉnh góc độ hoặc ánh sáng.")

        def on_finish(_b):
            try:
                calib = self.finish()
                status_widget.value = (
                    f"<b style='color:green'>✅ Hiệu chỉnh hoàn tất! "
                    f"RMS error: {calib.rms_error:.4f} px. "
                    f"Đã lưu vào {self.calib_path}</b>")
            except RuntimeError as e:
                status_widget.value = f"<b style='color:orange'>⚠ {e}</b>"

        def on_reset(_b):
            self.reset()
            status_widget.value = "<b>Trạng thái:</b> Đã reset. Số frame đã chụp: 0"

        capture_btn.on_click(on_capture)
        finish_btn.on_click(on_finish)
        reset_btn.on_click(on_reset)
        self.camera.observe(live_update, names="value")
        return self.camera

    def stop(self) -> None:
        if self.camera is not None:
            try:
                self.camera.unobserve_all()
            except Exception:
                pass
            try:
                self.camera.stop()
            except Exception:
                pass
        print("🔴 Camera đã dừng an toàn.")


def verify_undistortion(calib: CameraCalibration):
    """Tiết 26-27, cell kiểm tra: hiện video đã khử méo để đối chiếu.

    Đường thẳng, nhất là gần rìa màn hình, phải trông thẳng hơn
    so với trước hiệu chỉnh thì hiệu chỉnh mới đạt.
    """
    _need("cv2", cv2)
    _need("jetbot", Camera)
    import ipywidgets as widgets
    import traitlets
    from IPython.display import display

    K = calib.camera_matrix()
    dist = np.array(calib.dist_coeffs)
    print(f"📷 Đang hiển thị video đã khử méo. fx={calib.fx:.1f} "
          f"fy={calib.fy:.1f} cx={calib.cx:.1f} cy={calib.cy:.1f} "
          f"RMS={calib.rms_error:.4f} px")
    camera = Camera.instance(width=CAMERA_WIDTH, height=CAMERA_HEIGHT)
    verify_widget = widgets.Image(format="jpeg", width=640, height=480)
    display(verify_widget)

    def transform(frame):
        undistorted = cv2.undistort(frame, K, dist)
        _, jpeg = cv2.imencode(".jpg", undistorted)
        return bytes(jpeg)

    link = traitlets.dlink((camera, "value"), (verify_widget, "value"),
                           transform=transform)
    return camera, verify_widget, link


# ===========================================================================
# GIAI ĐOẠN 3 — TIẾT 28: NHẬN DIỆN APRILTAG (PERCEPTION)
# ===========================================================================
# Mục tiêu: chỉ nhận diện, chưa cho robot chạy.
# Mỗi frame: khử méo -> xám -> detector.detect(gray) -> vẽ khung xanh,
# tâm đỏ, ghi ID + khoảng cách; đồng thời cập nhật TagState cho giai đoạn sau.
# Kiểm tra: đặt 1 tag trước camera -> khung xanh + ID; di chuyển tag ->
# khung bám theo; thêm nhiều tag -> mỗi tag 1 khung riêng.

def tag_corners_3d(tag_size_m: float = TAG_SIZE_M):
    """4 góc tag trong không gian 3D (mặt phẳng Z=0), dùng cho solvePnP."""
    _need("numpy", np)
    s = tag_size_m / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]],
                    dtype=np.float32)


class AprilTagPerception:
    """Nhận diện AprilTag + ước lượng pose. Dùng chung cho Tiết 28-34."""

    def __init__(self, calib: Optional[CameraCalibration] = None,
                 tag_size_m: float = TAG_SIZE_M,
                 family: str = TAG_FAMILY):
        _need("cv2", cv2)
        _need("apriltag", apriltag)
        self.calib = calib or load_calibration()
        self.tag_size_m = tag_size_m
        self.detector = apriltag.Detector(
            apriltag.DetectorOptions(families=family))
        self.tag_state = TagState()
        self.camera = None
        self.frame_counter = 0

    # -- pose: từ 1 detection -> (x, y, z) theo mét ------------------------
    def get_pose(self, detection) -> Tuple[float, float, float]:
        """solvePnP: 4 góc 3D của tag <-> 4 góc 2D trên ảnh -> tvec (x, y, z)."""
        img_pts = detection.corners.astype(np.float32)
        _, _rvec, tvec = cv2.solvePnP(
            tag_corners_3d(self.tag_size_m), img_pts,
            self.calib.camera_matrix(),
            np.array(self.calib.dist_coeffs, dtype=np.float32))
        return float(tvec[0]), float(tvec[1]), float(tvec[2])

    def get_tag_distance(self, detection) -> float:
        """Khoảng cách tới tag (m) = độ dài vector tvec. (Tiết 28 dùng hàm này.)"""
        x, y, z = self.get_pose(detection)
        return float(np.linalg.norm([x, y, z]))

    # -- xử lý 1 frame: detect + vẽ overlay + cập nhật TagState ------------
    def process_frame(self, frame):
        """Trả về (ảnh đã vẽ overlay, danh sách detection).

        Chọn tag lớn nhất trong khung làm tag chính (max contourArea)
        để TagState không nhảy lung tung khi có nhiều tag — đúng code
        Tiết 29-30 / 31-34. Tiết 28 thì vẽ hết mọi tag tìm được.
        """
        K = self.calib.camera_matrix()
        dist = np.array(self.calib.dist_coeffs)
        undistorted = cv2.undistort(frame, K, dist)
        gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
        detections = self.detector.detect(gray)

        if detections:
            det = max(detections,
                      key=lambda d: cv2.contourArea(
                          d.corners.astype(np.float32)))
            try:
                x_m, y_m, z_m = self.get_pose(det)
                # SỬA TẠI CHỖ (không gán TagState mới) — Navigator đang giữ
                # tham chiếu tới self.tag_state, gán mới sẽ làm nó mù tag.
                self.tag_state.update(True, det.tag_id,
                                      float(det.center[0]), x_m, y_m, z_m)
            except Exception:
                self.tag_state.update(False)
        else:
            self.tag_state.clear()

        for det in detections:
            corners = det.corners.astype(int)
            for i in range(4):
                cv2.line(undistorted, tuple(corners[i]),
                         tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
            cx_tag, cy_tag = int(det.center[0]), int(det.center[1])
            cv2.circle(undistorted, (cx_tag, cy_tag), 5, (0, 0, 255), -1)
            cv2.putText(undistorted, f"id={det.tag_id}",
                        (corners[0][0], corners[0][1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            try:
                dist_m = self.get_tag_distance(det)
                dist_str = f"{dist_m:.2f} m"
            except Exception:
                dist_str = "N/A"
            cv2.putText(undistorted, dist_str, (cx_tag - 25, cy_tag + 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
        return undistorted, detections

    # -- live view trong Jupyter (Tiết 28) ----------------------------------
    def start_live_view(self, camera=None):
        """Hiện video detect trực tiếp + bảng text ID / tâm / khoảng cách / góc.

        camera: tái dùng camera đã mở (GĐ 1/2) thay vì mở mới.
        """
        _need("jetbot", Camera)
        import ipywidgets as widgets
        from IPython.display import display

        self.camera = camera if camera is not None else get_shared_camera()
        image_widget = widgets.Image(format="jpeg", width=640, height=480)
        text_widget = widgets.HTML()
        display(widgets.VBox([image_widget, text_widget]))

        def update(change):
            self.frame_counter += 1
            if self.frame_counter % 2 != 0:  # xử lý 1/2 frame cho nhẹ
                return
            frame = change["new"]
            img = frame.copy() if isinstance(frame, np.ndarray) else \
                cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return
            annotated, detections = self.process_frame(img)
            if detections:
                s = self.tag_state
                html = (
                    f"<div style='color:#00FF88;background:#111;padding:8px;"
                    f"font-family:monospace;width:640px'>"
                    f"ID: {s.tag_id} &nbsp;|&nbsp; Tâm: ({s.center_x:.0f}) "
                    f"&nbsp;|&nbsp; Pose (m): x={s.x_m:+.3f}, y={s.y_m:+.3f}, "
                    f"z={s.z_m:.3f}</div>")
            else:
                html = ("<div style='color:#888;background:#222;padding:8px;"
                        "width:640px;font-family:monospace'>"
                        "Không phát hiện tag nào</div>")
            _, jpeg = cv2.imencode(".jpg", annotated)
            image_widget.value = jpeg.tobytes()
            text_widget.value = html

        self.camera.observe(update, names="value")
        print("✅ Trình xem phát hiện AprilTag đang chạy. "
              "Đặt tag36h11 trước camera để phát hiện.")
        return self.camera

    def stop(self) -> None:
        if self.camera is not None:
            try:
                self.camera.unobserve_all()
            except Exception:
                pass
            try:
                self.camera.stop()
            except Exception:
                pass
        print("🔴 Camera đã dừng an toàn.")


# ===========================================================================
# GIAI ĐOẠN 4 — TIẾT 29-30: ĐIỀU HƯỚNG BẰNG APRILTAG (NAVIGATION)
# ===========================================================================
# Hai hàm duy nhất điều khiển robot, dùng chung TagState của Giai đoạn 3:
#   scan_for_tag()   — xoay tại chỗ đến khi thấy đúng tag ID mục tiêu.
#   approach_tag()   — căn lệch ngang trước, rồi tiến/lùi về đúng khoảng cách.
# Nguyên tắc approach (quan trọng, giữ nguyên thứ tự):
#   1. Mất tag -> dừng, chờ.  2. Đủ gần cả x và z -> dừng, xong.
#   3. Lệch ngang |x| > center_margin -> chỉ xoay căn giữa, chưa tiến.
#   4. Còn xa (z_err > 0) -> tiến; quá gần -> lùi nửa tốc độ.
# Ví dụ mẫu trong notebook: scan tag 1 (xoay trái, 0.06, 30 s)
# rồi approach tag 1 về 0.30 m (tiến 0.20, căn 0.04, dung sai 0.04).

class Navigator:
    """Điều khiển JetBot theo TagState. Cần Robot thật (jetbot.Robot)."""

    def __init__(self, tag_state: TagState, robot=None):
        _need("jetbot", Robot)
        self.tag_state = tag_state
        self.robot = robot if robot is not None else Robot()

    def scan_for_tag(self, target_tag_id: int = SINGLE_TARGET_TAG_ID,
                     direction: str = "left", turn_speed: float = 0.06,
                     timeout: float = 30.0, reacquire_time: float = 0.2,
                     stop_delay: float = 0.1, debug: bool = False) -> bool:
        """Xoay robot đến khi phát hiện đúng tag. Thấy -> True, hết giờ -> False."""
        t_start = time.time()
        left_speed, right_speed = (-turn_speed, turn_speed) \
            if direction == "left" else (turn_speed, -turn_speed)
        if debug:
            print(f"[scan] Đang tìm tag ID {target_tag_id}, xoay {direction}, "
                  f"tốc độ {turn_speed} ...")
        while time.time() - t_start < timeout:
            s = self.tag_state
            if s.seen and s.tag_id == target_tag_id:
                self.robot.stop()
                time.sleep(stop_delay)
                if debug:
                    print(f"[scan] ✅ Tìm thấy tag {target_tag_id}! "
                          f"Thời gian: {time.time() - t_start:.1f}s  "
                          f"z={s.z_m:.3f}m")
                return True
            self.robot.set_motors(left_speed, right_speed)
            time.sleep(reacquire_time)
        self.robot.stop()
        if debug:
            print(f"[scan] Hết thời gian ({timeout}s) — "
                  f"không tìm thấy tag {target_tag_id}.")
        return False

    def approach_tag(self, target_tag_id: int = SINGLE_TARGET_TAG_ID,
                     desired_z_m: float = SINGLE_TARGET_DESIRED_Z_M,
                     forward_speed: float = 0.2, turn_speed: float = 0.04,
                     center_margin: float = 0.1, stop_tolerance: float = 0.04,
                     timeout: float = 30.0, debug: bool = False) -> bool:
        """Tiến đến tag, dừng ở desired_z_m. Đạt -> True, hết giờ -> False."""
        t_start = time.time()
        if debug:
            print(f"[approach] Đang tiến đến tag {target_tag_id} — "
                  f"khoảng cách mục tiêu: {desired_z_m}m +/- {stop_tolerance}m")
        while time.time() - t_start < timeout:
            s = self.tag_state
            if not s.seen or s.tag_id != target_tag_id:
                self.robot.stop()
                if debug:
                    print("[approach] Mất tag — đang chờ ...")
                time.sleep(0.1)
                continue
            z_err = s.z_m - desired_z_m
            x_err = s.x_m
            if debug:
                print(f"[approach] z={s.z_m:.3f}m  z_err={z_err:+.3f}m  "
                      f"x_err={x_err:+.3f}m")
            # 1. Điều kiện dừng: đủ gần cả khoảng cách lẫn lệch ngang.
            if abs(z_err) <= stop_tolerance and abs(x_err) <= center_margin:
                self.robot.stop()
                if debug:
                    print(f"[approach] ✅ Đã dừng tại z={s.z_m:.3f}m")
                return True
            # 2. Căn chỉnh ngang trước (chưa tiến khi còn lệch).
            if abs(x_err) > center_margin:
                if x_err > 0:
                    self.robot.set_motors(turn_speed, -turn_speed)  # xoay phải
                else:
                    self.robot.set_motors(-turn_speed, turn_speed)  # xoay trái
                time.sleep(0.05)
                continue
            # 3. Điều chỉnh khoảng cách: xa -> tiến, gần quá -> lùi nửa tốc.
            if z_err > 0:
                self.robot.set_motors(forward_speed, forward_speed)
            else:
                self.robot.set_motors(-forward_speed * 0.5,
                                      -forward_speed * 0.5)
            time.sleep(0.05)
        self.robot.stop()
        if debug:
            print(f"[approach] Hết thời gian ({timeout}s).")
        return False

    def go_to_tag(self, target_tag_id: int = SINGLE_TARGET_TAG_ID,
                  direction: str = "left",
                  desired_z_m: float = SINGLE_TARGET_DESIRED_Z_M,
                  debug: bool = True) -> bool:
        """Chuỗi mẫu Tiết 29-30: scan rồi approach. Cả hai xong -> True."""
        if not self.scan_for_tag(target_tag_id, direction=direction,
                                 debug=debug):
            return False
        time.sleep(1.0)
        return self.approach_tag(target_tag_id, desired_z_m=desired_z_m,
                                 debug=debug)

    def stop(self) -> None:
        try:
            self.robot.stop()
        except Exception:
            pass


# ===========================================================================
# GIAI ĐOẠN 5 — TIẾT 31-34: THỬ THÁCH MÊ CUNG APRILTAG
# ===========================================================================
# Robot tự đi qua 4 waypoint theo BẢNG APRILTAG: TAG 0 -> 1 -> 2 -> 3.
# Mỗi bước = scan_for_tag() + approach_tag() với tham số riêng của tag đó
# (lấy từ APRILTAG_TABLE), nghỉ pause_after giây rồi sang bước sau.
# Dừng khẩn cấp: Kernel > Interrupt trong JupyterLab.
#
# Bảng tune tham số (notebook gốc — giữ nguyên để học sinh tự chỉnh):
#   Robot bỏ qua tag khi xoay  -> turn_speed (scan) giảm xuống 0.04-0.05
#   Scan quá chậm               -> turn_speed (scan) tăng lên 0.07-0.08
#   Robot đâm vào tường         -> desired_z_m tăng lên 0.5-0.6 m
#   Robot dừng quá xa           -> desired_z_m giảm xuống
#   Lệch sang một bên          -> center_margin giảm xuống 0.05
#   Rung lắc khi căn chỉnh      -> center_margin tăng lên 0.15
#   Overshoot khi tiến          -> forward_speed giảm xuống 0.15
#   Tiến quá chậm               -> forward_speed tăng lên 0.25
# Chiến thuật nâng cao: mỗi waypoint có tham số riêng — ví dụ desired_z_m
# lớn hơn ở góc hẹp, forward_speed nhỏ hơn ở đoạn cuối (tag đích đã làm vậy).

# WAYPOINTS = bảng AprilTag chuyển thành danh sách dict, để code chạy
# mê cung đọc đúng 1 nguồn sự thật duy nhất là APRILTAG_TABLE.
WAYPOINTS: List[Dict[str, Any]] = [asdict(t) for t in APRILTAG_TABLE]

# Bảng ghi kết quả — điền sau mỗi lần chạy (mẫu trong notebook gốc).
KET_QUA: List[Dict[str, Any]] = [
    # {"lan": 1, "thoi_gian": 0.0, "hoan_thanh": False,
    #  "dung_o_tag": None, "ghi_chu": ""},
]


def print_ket_qua(ket_qua: List[Dict[str, Any]] = KET_QUA) -> None:
    """In bảng kết quả + thời gian tốt nhất (y hệt cell ghi chép gốc)."""
    if not ket_qua:
        print("Chưa có kết quả. Chạy thử thách trước rồi điền vào đây.")
        return
    print(f"{'Lần':>4} | {'Thời gian':>10} | {'HT':>4} | Ghi chú")
    print("-" * 50)
    for r in ket_qua:
        ht = "✅" if r["hoan_thanh"] else f"❌ T{r['dung_o_tag']}"
        print(f"{r['lan']:>4} | {r['thoi_gian']:>8.2f}s | {ht:>4} | {r['ghi_chu']}")
    best = min((r for r in ket_qua if r["hoan_thanh"]),
               key=lambda r: r["thoi_gian"], default=None)
    if best:
        print(f"\n🏆 Thời gian tốt nhất: {best['thoi_gian']:.2f}s "
              f"(lần {best['lan']})")


class MazeRunner:
    """Chạy mê cung TAG 0 -> 1 -> 2 -> 3 bằng Navigator + TagState."""

    def __init__(self, tag_state: TagState, navigator: Optional[Navigator] = None,
                 waypoints: Optional[List[AprilTagInfo]] = None):
        self.tag_state = tag_state
        self.navigator = navigator or Navigator(tag_state)
        self.waypoints = waypoints or APRILTAG_TABLE

    def run_maze(self, debug: bool = True) -> Tuple[bool, float, Optional[int]]:
        """Chạy toàn bộ mê cung.

        Trả về (thành công?, tổng thời gian giây, tag dừng lại nếu thất bại).
        Trước khi chạy: robot đúng vị trí xuất phát, 4 tag dán đúng vị trí,
        khu vực an toàn, không có chướng ngại vật ngoài mê cung.
        """
        print("🏁 BẮT ĐẦU THỬ THÁCH MÊ CUNG!")
        print("   Lộ trình: TAG " +
              " → TAG ".join(str(w.tag_id) for w in self.waypoints))
        print("-" * 50)
        t_total_start = time.time()
        failed_tag: Optional[int] = None

        for step, wp in enumerate(self.waypoints):
            print(f"\n[Bước {step + 1}/{len(self.waypoints)}] TAG {wp.tag_id}")
            t_step = time.time()
            found = self.navigator.scan_for_tag(
                target_tag_id=wp.tag_id, direction=wp.direction,
                turn_speed=wp.turn_speed_scan, timeout=wp.scan_timeout,
                reacquire_time=0.2, stop_delay=0.15, debug=debug)
            if not found:
                print(f"❌ Không tìm thấy TAG {wp.tag_id}! Dừng lại.")
                self.navigator.stop()
                failed_tag = wp.tag_id
                break
            reached = self.navigator.approach_tag(
                target_tag_id=wp.tag_id, desired_z_m=wp.desired_z_m,
                forward_speed=wp.forward_speed, turn_speed=wp.approach_turn,
                center_margin=wp.center_margin,
                stop_tolerance=wp.stop_tolerance,
                timeout=wp.approach_timeout, debug=debug)
            if not reached:
                print(f"❌ Không thể tiến đến TAG {wp.tag_id}! Dừng lại.")
                self.navigator.stop()
                failed_tag = wp.tag_id
                break
            print(f"✅ TAG {wp.tag_id} hoàn thành! "
                  f"Thời gian bước: {time.time() - t_step:.1f}s")
            if wp.pause_after > 0:
                time.sleep(wp.pause_after)

        t_total = time.time() - t_total_start
        print("\n" + "=" * 50)
        success = failed_tag is None
        if success:
            print("🏆 HOÀN THÀNH MÊ CUNG!")
            print(f"   Tổng thời gian: {t_total:.2f} giây")
            print(f"   Số waypoint: {len(self.waypoints)}")
        else:
            print(f"⚠️  Dừng lại ở TAG {failed_tag}")
            print(f"   Thời gian đã chạy: {t_total:.2f} giây")
        print("=" * 50)
        return success, t_total, failed_tag


# ===========================================================================
# CHẠY TỪNG PHẦN vs CHẠY MỘT LƯỢT — 2 chế độ chính thức của module
# ===========================================================================
# Thông số nào lấy ở giai đoạn nào (đừng chạy một lượt để "đo" chúng):
#   GĐ 2 -> fx, fy, cx, cy, dist_coeffs, RMS   (lưu camera_calibration.json)
#   GĐ 3 -> TAG_SIZE_M đúng chưa, tag detect ở xa bao nhiêu, pose có nhảy không
#   GĐ 4 -> turn_speed, forward_speed, center_margin, desired_z_m, stop_tolerance
#   GĐ 5 -> không sinh thông số mới, chỉ dùng lại thông số của GĐ 2-4.
# Vì vậy: lần đầu + mỗi lần đổi camera/tag/sân -> chạy từng phần để lấy
# thông số; các lần chạy sau (thi, demo, kiểm tra) -> chạy một lượt.

def run_all(target: str = "maze", target_tag_id: int = SINGLE_TARGET_TAG_ID,
            direction: str = "left", debug: bool = True):
    """CHẠY MỘT LƯỢT trên JetBot: perception + navigation (+ maze).

    Điều kiện tiên quyết: đã có camera_calibration.json THẬT (xem
    require_real_calibration()). Chưa có -> dừng lại, báo chạy GĐ 2 trước.
    Chỉ mở ĐÚNG 1 camera, dùng CHUNG 1 TagState cho perception và
    Navigator, dọn dẹp camera + robot trong finally dù thành hay bại.

    target="maze"   -> đi hết TAG 0 -> 1 -> 2 -> 3, trả về như run_maze().
    target="single" -> chỉ đi 1 tag (mặc định tag 1, dừng 0.30 m).
    """
    calib = require_real_calibration()
    perc = AprilTagPerception(calib)
    camera = get_shared_camera()
    nav = Navigator(perc.tag_state)  # cùng 1 TagState với perc — bắt buộc
    try:
        perc.start_live_view(camera=camera)
        time.sleep(1.0)  # chờ callback camera cập nhật TagState vài frame
        if target == "maze":
            return MazeRunner(perc.tag_state, navigator=nav).run_maze(debug=debug)
        if target == "single":
            ok = nav.go_to_tag(target_tag_id, direction=direction,
                               debug=debug)
            return ok, None, None if ok else target_tag_id
        raise ValueError("target phải là 'maze' hoặc 'single'.")
    finally:
        try:
            nav.stop()
        except Exception:
            pass
        perc.stop()


def run_stage_summary() -> None:
    """In checklist chạy từng phần — dán vào sổ tay / phiếu thực hành."""
    print("CHẠY TỪNG PHẦN ĐỂ LẤY THÔNG SỐ (làm 1 lần, theo thứ tự):")
    print("  GĐ 1  setup_camera()                       -> camera sống? live feed?")
    print("  GĐ 2  CameraCalibrator().start_live_view() -> camera_calibration.json")
    print("        (chụp 10-15 frame ô cờ, bấm Hoàn thành, rồi stop_camera())")
    print("  GĐ 3  AprilTagPerception.start_live_view() -> detect được? TAG_SIZE đúng?")
    print("  GĐ 4  Navigator.go_to_tag(1)               -> tune scan/approach")
    print("  GĐ 5  MazeRunner.run_maze()                -> đi hết TAG 0->1->2->3")
    print("CHẠY MỘT LƯỢT SAU ĐÓ (đã có thông số): run_all('maze')")
    print("  -> đọc lại file hiệu chỉnh, 1 camera, 1 TagState chung, tự dọn dẹp.")


# ===========================================================================
# CHẠY NHANH TỪ TERMINAL — chỉ kiểm tra bảng/tham số, không cần camera
# ===========================================================================

def main(argv: Optional[List[str]] = None) -> int:
    import argparse
    p = argparse.ArgumentParser(
        description="AprilTag JetBot — 1 module cho Tiết 25 -> 31-34.")
    p.add_argument("--list-tags", action="store_true",
                   help="In bảng AprilTag (ID, vị trí, tham số).")
    p.add_argument("--list-waypoints", action="store_true",
                   help="In lộ trình mê cung TAG 0 -> 1 -> 2 -> 3.")
    p.add_argument("--stage", choices=["camera", "calibration", "perception",
                                       "navigation", "maze"],
                   help="Giai đoạn muốn chạy trên JetBot.")
    p.add_argument("--dry-run", action="store_true",
                   help="Chỉ in kế hoạch chạy, không đụng phần cứng.")
    args = p.parse_args(argv)

    if args.list_tags:
        print_apriltag_table()
        return 0
    if args.list_waypoints:
        for w in APRILTAG_TABLE:
            print(f"Bước TAG {w.tag_id}: {w.role} | {w.position} | "
                  f"scan {w.direction} {w.turn_speed_scan} | "
                  f"dừng {w.desired_z_m} m, tiến {w.forward_speed}")
        return 0
    if args.stage == "maze" and args.dry_run:
        print("Kế hoạch mê cung (dry-run, không chạy robot):")
        for w in APRILTAG_TABLE:
            print(f"  TAG {w.tag_id} ({w.position}): scan {w.direction}, "
                  f"approach về {w.desired_z_m} m")
        return 0
    p.print_help()
    print("\nGợi ý: python3 apriltag_jetbot.py --list-tags")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
