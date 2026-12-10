# Đặc tả Cập nhật Mô phỏng 3D: Mê cung AprilTag & Vẽ Quỹ đạo theo Code cho NVIDIA JetBot

Tài liệu này là bản đặc tả kỹ thuật hoàn chỉnh dùng để cập nhật trực tiếp vào dự án có sẵn **NVIDIA JetBot ROS AI Kit 3D Studio** (Vite + Vanilla TypeScript + Three.js, tác giả hiển thị: **Nguyễn Ngọc Kim Ngân 11A**) trên Google AI Studio mà **không làm hỏng hoặc thay đổi logic của 4 chế độ cũ**.

## 1. Nguyên tắc tích hợp vào dự án hiện có (Không sửa code cũ)

- **Giữ nguyên 100% phần mềm hiện có**:
  - Giữ nguyên 4 chế độ đã hoàn thiện: `01 Khám phá & Linh kiện`, `02 Lắp đặt & Exploded View`, `03 Giả lập Lái & ROS Lidar`, `04 Telemetry & Sơ đồ Đấu nối`.
  - Không chỉnh sửa cấu trúc hình học của `src/jetbotModel.ts`, không phá vỡ API của `src/kinematics.ts` và giữ nguyên **6/6 unit test** trong `src/kinematics.test.ts` ở trạng thái pass.
  - Giữ nguyên nhãn tác giả **`Nguyễn Ngọc Kim Ngân 11A`** ở góc trên bên trái thanh tiêu đề, giữ quy ước **không dùng `backdrop-filter` đè lên WebGL** trong `src/index.css`.
- **Điểm chèn tối thiểu & tách module độc lập**:
  - `index.html`: thêm nút chuyển **Chế độ `05 Mê cung AprilTag`** trên thanh điều hướng, thêm khung HUD tối giản nền trong suốt (có nút tắt/bật) cho chế độ 05, và thêm **khung nhập code vẽ quỹ đạo** dùng chung trong các chế độ mô phỏng chuyển động (`03` và `05`).
  - `src/index.ts`: chỉ bổ sung vòng đời `mount / update / unmount` cho Chế độ `05` và gắn bộ điều khiển vẽ quỹ đạo theo code vào Chế độ `03` và `05`.
  - Tạo các file module mới hoàn toàn độc lập:
    - `src/apriltagTextures.ts`: sinh texture chuẩn họ `tag36h11` cho ID `0, 1, 2, 3`.
    - `src/apriltagMazeScene.ts`: dựng căn phòng thực tế theo tỉ lệ xích, tường mê cung, vạch đỏ giới hạn, 4 bảng AprilTag kéo thả được bằng chuột và hệ thống vật cản thực tế.
    - `src/apriltagNavigator.ts`: bộ nhận diện Camera ảo (Line-of-Sight), LIDAR kiểm tra vật cản, state machine `SCAN -> APPROACH` và trình chạy mê cung 3 lượt bám sát `apriltag_jetbot.py`.
    - `src/botCodeDrawer.ts`: bộ phân tích lệnh code an toàn (không dùng `eval`), trình điều khiển bot chạy theo lệnh và hệ thống bút vẽ 3D "bot đi tới đâu vẽ tới đó" (hình vuông, tam giác, đường gấp khúc).

## 2. Không gian căn phòng thực tế & Mê cung 4 trạm AprilTag

### 2.1. Tỉ lệ xích & thiết kế không gian tối giản
- **Quy ước tỉ lệ xích**: khóa chuẩn **1 đơn vị Three.js = 1,00 m** (quy đổi thống nhất theo tỉ lệ mô hình JetBot từ `buildJetBotModel()` sao cho chiều rộng thân xe tương ứng kích thước thực ~`0,18 m`–`0,20 m` và cạnh bảng AprilTag đúng `0,15 m`).
- **Căn phòng thực tế**:
  - Kích thước sàn gợi ý: **`4,00 m × 4,00 m`** (có thể hiệu chỉnh hằng số `ROOM_SIZE_M` tại đầu `src/apriltagMazeScene.ts`), bề mặt sàn phẳng màu xám/bê tông nhạt thực tế kèm vạch chia ô chuẩn `0,50 m` mảnh để quan sát cự ly.
  - Tường bao quanh cao `0,60 m` (màu trung tính thực tế), vách ngăn mê cung đơn giản bám sát bài học, **tuyệt đối không trang trí đồ họa rườm rà hay hiệu ứng neon**.
  - **Vạch đỏ giới hạn (`#dc2626`)**: kẻ vạch đỏ rõ nét dọc mép tường và ranh giới khu vực cấm; định nghĩa hộp giới hạn an toàn để kiểm tra theo từng khung hình, đảm bảo **JetBot không bao giờ vượt vạch đỏ**.

### 2.2. Bảng thông số 4 trạm AprilTag (khớp `APRILTAG_TABLE` trong `apriltag_jetbot.py`)

Sơ đồ lộ trình chuẩn: `[START] -> TAG 0 -> TAG 1 -> TAG 2 -> TAG 3 [FINISH]`.

| Tag ID | Vai trò | Vị trí trong mê cung | Hướng quét (`direction`) | Tốc độ quét / tiến | Cự ly dừng (`desired_z_m`) | Dung sai (`stop_tolerance` / `center_margin`) | Nghỉ sau trạm (`pause_after`) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **TAG 0** | Waypoint 1 — Bắt đầu | Trên giữa | `left` | `0,06` / `0,20` | `0,40 m` | `±0,05 m` / `0,10 m` | `0,8 s` |
| **TAG 1** | Waypoint 2 | Phải | `right` | `0,06` / `0,20` | `0,40 m` | `±0,05 m` / `0,10 m` | `0,8 s` |
| **TAG 2** | Waypoint 3 | Dưới giữa | `left` | `0,06` / `0,20` | `0,40 m` | `±0,05 m` / `0,10 m` | `0,8 s` |
| **TAG 3** | Waypoint 4 — ĐÍCH | Trái | `left` | `0,06` / `0,15` | `0,30 m` | `±0,04 m` / `0,08 m` | `0,0 s` |

## 3. Bảng AprilTag chuẩn `tag36h11` & Kéo thả bằng chuột

- **Chuẩn hiển thị**:
  - Họ tag: **`tag36h11`**, đủ 4 ID **`0, 1, 2, 3`**.
  - Kích thước vật lý trên không gian 3D: **`0,15 m × 0,15 m`** (`TAG_SIZE_M = 0.15`), in trên tấm nền trắng phẳng có viền quiet zone, gắn trên chân đế đứng đơn giản sao cho tâm tag ngang tầm ống kính camera CSI của JetBot.
  - Sinh ảnh sắc nét (`CanvasTexture`, `magFilter = THREE.NearestFilter`, không mờ nhòe) đúng ma trận bit `tag36h11` cho ID `0..3` (ưu tiên tải ảnh thật nếu có trong `/public/assets/apriltag/`, dự phòng bằng bộ sinh bit-matrix chuẩn trong `src/apriltagTextures.ts`).
- **Tương tác kéo thả bằng chuột**:
  - Sử dụng `THREE.Raycaster` bắt sự kiện `pointerdown / pointermove / pointerup` lên các bảng AprilTag.
  - Khi người dùng kéo bảng tag: tự động tạm khóa `OrbitControls`, di chuyển bảng tag mượt theo mặt phẳng sàn trong phạm vi phòng (có tùy chọn giữ hướng mặt tag nhìn vào trong mê cung hoặc xoay hướng bằng phím `Q/E` khi đang chọn).
  - Hỗ trợ kéo bảng tag **ngay cả khi JetBot đang chạy tự động** để kiểm thử khả năng tự tìm lại đường.

## 4. Camera ảo, Nhận diện AprilTag & Cảm biến Vật cản (LIDAR + Camera)

### 4.1. Camera ảo & Nhận diện AprilTag có kiểm tra che khuất
- Gắn `PerspectiveCamera` ảo đúng vị trí cụm camera CSI IMX219 trên JetBot (mô phỏng khung ảnh `640 × 480`, thông số hiệu chỉnh `fx = 620, fy = 620, cx = 320, cy = 240`).
- Cập nhật đối tượng dùng chung `TagState` (`seen, tag_id, center_x, x_m, y_m, z_m`) mỗi khung hình theo đúng 3 điều kiện bắt buộc:
  1. **Trong tầm nhìn (FOV)**: tâm tag nằm trong góc nhìn camera và khoảng cách hợp lệ.
  2. **Đúng mặt trước**: mặt in họa tiết tag hướng về phía camera (không nhận diện từ phía sau lưng bảng).
  3. **Không bị che khuất (Line-of-Sight)**: bắn tia `Raycaster` từ vị trí ống kính camera tới tâm và 4 góc bảng tag; nếu tia chạm tường mê cung hoặc vật cản trước khi chạm bảng tag thì **không được nhận diện**.
- Khi thấy nhiều tag cùng lúc, chọn tag có diện tích chiếu lớn nhất trên khung hình làm tag chính (khớp `max(contourArea)` trong `apriltag_jetbot.py`).
- **Độ chính xác yêu cầu**: khi đặt từng bảng tag (ID `0–3`) cách camera **`0,80 m`**, hệ thống nhận đúng ID và trả về tọa độ `z_m` có sai số **`≤ 0,10 m`** (cả 4 tag).

### 4.2. Cảm biến vật cản (RPLIDAR A1 & Camera ảo)
- **Vật cản chân thật**:
  - Các khối hộp/trụ vật lý thực tế đặt trực tiếp trên sàn (không hiệu ứng thừa), tham gia đầy đủ vào va chạm, tia quét LIDAR và che khuất đường ngắm Camera.
  - Người dùng có thể kéo thả vật cản có sẵn hoặc thêm/xóa vật cản, kể cả đặt trực tiếp ngay trước bảng AprilTag.
- **RPLIDAR A1**:
  - Quét 360° bằng `Raycaster` ở cao độ đầu quét RPLIDAR trên đỉnh JetBot.
  - Ở cự ly vật cản **`0,40 m`**, LIDAR đo được khoảng cách với sai số **`≤ 0,10 m`**.
  - **Ngưỡng dừng an toàn**: khi khoảng cách vật cản trong cung phía trước **`≤ 0,50 m`**, hệ thống lập tức phát cờ dừng an toàn (`obstacleStop = true`), ngắt lệnh tiến để bot không đâm vật cản.
- **Camera phân biệt đường trống / vật cản**:
  - Phân tích vùng nhìn phía trước của camera ảo và hiển thị rõ trạng thái nhị phân: **`Đường trống`** hoặc **`Vật cản`** (kèm khoảng cách ước lượng).

## 5. Điều khiển tự hành Mê cung & Tự tìm lại đường

Cài đặt `AprilTagNavigator` trong `src/apriltagNavigator.ts` bám sát `Navigator` và `MazeRunner` của `apriltag_jetbot.py`:

1. **Trạng thái `SCAN` (Quét tìm tag)**:
   - Xoay tại chỗ với tốc độ **`0,06`** theo chiều `direction` của trạm mục tiêu (`left` cho TAG 0, 2, 3; `right` cho TAG 1).
   - Ngay khi `TagState.seen === true && TagState.tag_id === target_tag_id` → dừng xoay, nghỉ `0,15 s`, chuyển sang `APPROACH`.
2. **Trạng thái `APPROACH` (Căn giữa & tiến tới)**:
   - **Kiểm tra an toàn ưu tiên cao nhất**:
     - Nếu LIDAR phát hiện vật cản phía trước **`≤ 0,50 m`** → dừng ngay lập tức, chuyển sang xử lý tránh vật cản cục bộ (xoay tìm hướng trống trong giới hạn không vượt vạch đỏ) hoặc chờ đường trống.
     - Nếu sắp chạm hoặc vượt **vạch đỏ** → chặn chuyển động tiến, lùi nhẹ/xoay vào trong hành lang.
   - **Kiểm tra mất tag động (khi người kéo tag hoặc vật cản che mất tag)**:
     - Dừng xe, chờ `reacquire` ngắn (`~0,4 s`). Nếu vẫn không thấy tag mục tiêu → tự động quay lại trạng thái **`SCAN`** để tìm lại vị trí mới của tag và tiếp tục hành trình.
   - **Điều kiện hoàn thành trạm**:
     - Khi `|z_m - desired_z_m| ≤ stop_tolerance` và `|x_m| ≤ center_margin` → dừng xe, ghi nhận hoàn thành trạm, nghỉ `pause_after` (`0,8 s` cho TAG 0–2; `0,0 s` cho TAG 3) rồi chuyển sang trạm kế tiếp.
   - **Ưu tiên căn giữa ngang**:
     - Nếu `|x_m| > center_margin` → chỉ xoay tại chỗ tốc độ **`0,04`** về phía tag (chưa tiến).
   - **Điều chỉnh khoảng cách**:
     - Nếu `z_m > desired_z_m` → tiến thẳng với `forward_speed` (`0,20`; riêng TAG 3 là `0,15`).
     - Nếu `z_m < desired_z_m` → lùi với nửa tốc độ (`-forward_speed * 0.5`).
3. **Chế độ chạy 3 lượt liên tiếp**:
   - Cung cấp chế độ **Chạy 1 lượt** và **Chạy 3 lượt (`1/3 -> 3/3`)**: sau mỗi lượt hoàn thành TAG 3, ghi kết quả (thời gian, số tag đạt `4/4`, va chạm `0`, vượt vạch đỏ `0`), tự đặt lại bot về vị trí xuất phát và chạy lượt kế tiếp cho đủ 3 lần.

## 6. Tính năng Bot đi tới đâu vẽ tới đó theo khung nhập Code (Chế độ 03 & Chế độ 05)

Tích hợp mô-đun **`src/botCodeDrawer.ts`** dùng chung cho **mỗi chế độ mô phỏng chuyển động** (Chế độ `03 Giả lập Lái & ROS Lidar` và Chế độ `05 Mê cung AprilTag`).

### 6.1. Cơ chế vẽ quỹ đạo thời gian thực trên sàn 3D
- Gắn đầu bút ảo tại tâm chiếu xuống sàn của JetBot (`y = 0,004 m` để tránh z-fighting với mặt sàn).
- Khi bút đang hạ (`penDown = true`), mỗi khi bot dịch chuyển một đoạn `≥ 0,01 m`, hệ thống nối thêm đỉnh mới vào nét vẽ 3D (`THREE.Line` hoặc dải mesh mảnh rõ nét), tạo hiệu ứng **bot đi tới đâu nét vẽ hiện ra liền mạch tới đó**.
- Hỗ trợ nhiều nét vẽ rời nhau khi nâng/hạ bút, đổi màu nét vẽ và nút **Xóa nét vẽ** bất kỳ lúc nào.

### 6.2. Khung nhập Code & Bộ lệnh hỗ trợ
- Đặt một **khung nhập code gọn nhẹ, nền trong suốt, thu gọn/tắt được** trong giao diện của cả Chế độ `03` và Chế độ `05`.
- Cài đặt bộ phân tích cú pháp an toàn (parser dòng lệnh tùy biến, **không dùng `eval` hay `new Function`**), hỗ trợ các lệnh sau:

| Lệnh | Ý nghĩa | Ví dụ |
| --- | --- | --- |
| `forward(m)` / `tien(m)` | Tiến thẳng `m` mét | `forward(0.8)` |
| `backward(m)` / `lui(m)` | Lùi thẳng `m` mét | `backward(0.4)` |
| `left(deg)` / `trai(deg)` | Xoay trái tại chỗ `deg` độ | `left(90)` |
| `right(deg)` / `phai(deg)` | Xoay phải tại chỗ `deg` độ | `right(120)` |
| `square(m)` / `hinh_vuong(m)` | Bot tự chạy và vẽ hình vuông cạnh `m` mét (4 lần: tiến `m`, xoay `90°`) | `square(0.8)` |
| `triangle(m)` / `hinh_tam_giac(m)` | Bot tự chạy và vẽ tam giác đều cạnh `m` mét (3 lần: tiến `m`, xoay `120°`) | `triangle(0.8)` |
| `repeat(n) { ... }` | Lặp lại khối lệnh bên trong `n` lần | `repeat(4) { forward(0.8); left(90); }` |
| `pen_down()` / `pen_up()` | Hạ bút vẽ / Nhấc bút không vẽ | `pen_down()` |
| `color("#hex")` | Đổi màu nét vẽ | `color("#76B900")` |
| `clear()` | Xóa toàn bộ nét đã vẽ trên sàn | `clear()` |

- **Hai đoạn code mẫu nạp nhanh (1 chạm)** ngay trên khung nhập code:
  - Nút **`Hình vuông`**:
    ```text
    clear()
    color("#76B900")
    pen_down()
    repeat(4) {
      forward(0.8)
      left(90)
    }
    ```
  - Nút **`Hình tam giác`**:
    ```text
    clear()
    color("#00a8ff")
    pen_down()
    repeat(3) {
      forward(0.8)
      left(120)
    }
    ```
- **Nguyên tắc thực thi**:
  - Hàng đợi lệnh thực thi từng bước theo thời gian thực qua động học vi sai (`stepDifferentialDrive`), bánh xe quay thật, **không dịch chuyển tức thời**.
  - Khi gặp vật cản LIDAR `≤ 0,50 m` hoặc sắp vượt vạch đỏ (trong Chế độ 05), bot dừng an toàn và báo trạng thái trên thanh thông báo gọn.
  - Nếu người dùng gõ sai cú pháp, hiển thị báo lỗi ngắn gọn kèm số dòng ngay dưới khung nhập code.

## 7. Yêu cầu Giao diện tối giản, nền trong suốt

- **Tối giản & hạn chế chỉ dẫn**: không viết đoạn hướng dẫn dài dòng che màn hình 3D; nhãn nút ngắn gọn, dễ hiểu.
- **Nền trong suốt**: các cụm điều khiển và bảng thông số của Chế độ `05` (cũng như khung nhập code) dùng nền trong suốt hoặc bán trong suốt rất nhẹ (`rgba(9, 12, 16, 0.35)` + viền mảnh), **không dùng `backdrop-filter`** để đảm bảo hiệu năng WebGL.
- **Tắt/bật giao diện hoàn toàn**: có nút **`Ẩn HUD`** (và phím tắt `[H]`) tắt toàn bộ bảng thông số, khung code và thanh nút khi không cần, chỉ giữ lại 1 nút nhỏ trong suốt ở góc màn hình để mở lại.
- Thông số hiển thị tối giản trong Chế độ 05:
  - Trạm mục tiêu (`TAG 0`–`TAG 3`) & lượt chạy (`1/3`–`3/3`).
  - Trạng thái Camera (`Đường trống` / `Vật cản`) & Tag đang thấy (`ID`, `x_m`, `z_m`).
  - Khoảng cách LIDAR phía trước (`m`) & cảnh báo dừng (`≤ 0,50 m`).

## 8. Bộ tiêu chí kiểm tra & nghiệm thu bắt buộc

Chỉ coi là hoàn thành khi vượt qua toàn bộ các mục kiểm tra sau (không có lỗi console):

| STT | Hạng mục kiểm tra | Điều kiện đạt |
| --- | --- | --- |
| 1 | **Build & hồi quy dự án cũ** | `tsc --noEmit`, `vite build`, 6/6 test `src/kinematics.test.ts` pass; 4 chế độ cũ (`01`–`04`) và nhãn `Nguyễn Ngọc Kim Ngân 11A` hoạt động nguyên vẹn. |
| 2 | **Nhận diện AprilTag (`0,80 m`)** | Đặt lần lượt TAG `0, 1, 2, 3` cách camera `0,80 m`: nhận đúng ID và sai số `|z_m - 0,80| ≤ 0,10 m` cho cả 4 tag. |
| 3 | **Cảm biến vật cản** | Đặt vật cản ở `0,40 m`: LIDAR báo sai số `≤ 0,10 m`; bot tự dừng khi `≤ 0,50 m`; Camera phân biệt đúng `Đường trống` và `Vật cản`. |
| 4 | **Chạy mê cung 3 lần liên tiếp** | Hoàn thành đủ chuỗi `TAG 0 -> 1 -> 2 -> 3` cả 3 lần, đúng tốc độ quét `0,06`, tiến `0,20` (TAG 3: `0,15`), dừng `0,40 m` (TAG 3: `0,30 m`), **0 lần đâm vật cản**, **0 lần vượt vạch đỏ**. |
| 5 | **Kéo bảng AprilTag giữa chừng** | Khi bot đang tiến tới tag, dùng chuột kéo bảng tag sang vị trí khác: bot nhận biết mất tag, tự quét tìm lại đường và tiếp tục hoàn thành trạm. |
| 6 | **Đặt vật cản chặn trước tag** | Đặt vật cản ngay trước mặt bảng tag: camera không còn nhận diện xuyên vật cản, LIDAR kích hoạt dừng an toàn `≤ 0,50 m`, bot không đâm vật. |
| 7 | **Vẽ hình vuông & tam giác theo code** | Nhập và chạy code hình vuông (`90°`) và hình tam giác (`120°`) trong khung nhập code của cả Chế độ `03` và Chế độ `05`: bot di chuyển thực tế và vẽ liền nét đúng hình trên mặt sàn. |
| 8 | **Giao diện tối giản** | Nền trong suốt, không trang trí rườm rà, bật/tắt ẩn hoàn toàn giao diện hoạt động mượt trên độ phân giải `1440 × 900`. |
