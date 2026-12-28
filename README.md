<div align="center">

# ZIRO — Robot Đồng Hành AI Di Động Hai Bánh Tự Cân Bằng

**“Beyond, Beside — Đưa trí tuệ nhân tạo bước ra khỏi màn hình”**

*Hồ sơ bản vẽ thiết kế 3D CAD, cấu trúc lắp ráp mô-đun và trình xem 3D tương tác — Đội thi Ziro Tech (Học viện Công nghệ Bưu chính Viễn thông – PTIT) • P-Innovation 2027*

[![Live 3D Studio](https://img.shields.io/badge/Mở_Bản_Vẽ_3D_Tương_Tác-Live_WebGL2-C81E1E?style=for-the-badge)](https://tessal-hub.github.io/ziro-robot-3d/)
[![CAD Assembly](https://img.shields.io/badge/3D_CAD-224_Solids_Valid-0F766E?style=for-the-badge)](#3-danh-mục-bản-vẽ-3d-và-cấu-trúc-kho)
[![Format](https://img.shields.io/badge/Formats-STEP_%7C_FCStd_%7C_STL-143A4A?style=for-the-badge)](#3-danh-mục-bản-vẽ-3d-và-cấu-trúc-kho)

<br>

<img src="./assets/ziro_hero_studio.jpg" alt="ZIRO 3D Studio Render" width="680"/>

</div>

---

## 1. Trải Nghiệm Bản Vẽ 3D Tương Tác

Kho lưu trữ tích hợp sẵn **trình xem 3D WebGL2 tương tác (`index.html`)** dựng trực tiếp từ **224 khối đặc FreeCAD**, hoạt động hoàn toàn độc lập không cần cài đặt phần mềm CAD hay phụ thuộc máy chủ ngoài:

- **Xem trực tiếp trên trình duyệt:** Mở ngay **[https://tessal-hub.github.io/ziro-robot-3d/](https://tessal-hub.github.io/ziro-robot-3d/)** trên máy tính hoặc điện thoại.
- **Xem trực tiếp trên máy cá nhân:** Tải kho về máy và nhấp đúp mở tệp [`index.html`](./index.html) bằng Chrome / Edge / Firefox.
- **Các tính năng tương tác hỗ trợ Ban Giám khảo kiểm tra thiết kế:**
  - **Xoay 360°, phóng to/thu nhỏ, chọn góc nhìn nhanh:** *3/4 Studio*, *X-Ray Nội Thất*, *Khớp Chân IK*, *Kill-Switch Sau*.
  - **Chế độ X-Ray (`[X]`) & Thanh Tách Lớp (`[5]`):** Quan sát toàn bộ kết cấu bên trong gồm khung nhôm CNC, pack pin 6S2P, Raspberry Pi 5 + AI HAT+, mạch điều khiển STM32 và hệ truyền động 6 động cơ QDD.
  - **Nhấp chọn trực tiếp lên từng chi tiết 3D:** Tự động làm nổi bật và hiển thị vai trò kỹ thuật của từng cụm linh kiện.
  - **Mô phỏng cân bằng & cơ chế an toàn:** Thử tác động lực xô (`[1]`/`[Q]`), leo gờ 15 mm (`[2]`), mô phỏng mất kết nối Host > 100 ms tự hạ thân an toàn (`[3]`) và công tắc ngắt nguồn cứng Camera/Micro (`[Space]`).

---

## 2. Tổng Quan Thiết Kế 3D & Bối Cảnh Ứng Dụng

### 2.1. Hình chiếu 3 góc nhìn trực giao (Mặt trước – Mặt bên – Mặt sau)

<p align="center">
  <img src="./assets/ziro_3view_annotated.jpg" alt="ZIRO 3-View Engineering" width="100%"/>
</p>

### 2.2. Cấu trúc tách lớp mô-đun (224 khối đặc chuẩn STEP)

<p align="center">
  <img src="./assets/ziro_exploded_modular.jpg" alt="ZIRO Exploded Modular Assembly" width="82%"/>
</p>

### 2.3. Một nền tảng phần cứng — Ba vai trò ứng dụng thực tế (B2C & B2B)

<table>
  <tr>
    <td width="33.3%" align="center">
      <img src="./assets/ziro_env_living_room.jpg" alt="AI Companion" width="100%"/><br/>
      <b>AI Companion • Gia đình</b><br/>
      <sub>Bạn đồng hành cảm xúc, tự di chuyển trò chuyện và phản hồi chạm tại căn hộ đô thị.</sub>
    </td>
    <td width="33.3%" align="center">
      <img src="./assets/ziro_env_study_desk.jpg" alt="AI Assistant" width="100%"/><br/>
      <b>AI Assistant • Học tập &amp; WFH</b><br/>
      <sub>Nhắc lịch, hỗ trợ học tập chủ động cho trẻ nhỏ và tương tác tiếng Việt tự nhiên.</sub>
    </td>
    <td width="33.3%" align="center">
      <img src="./assets/ziro_env_cafe_mascot.jpg" alt="AI Mascot B2B" width="100%"/><br/>
      <b>AI Mascot • Café, Showroom, STEM</b><br/>
      <sub>Linh vật đứng sàn đón khách theo kịch bản thương hiệu, bảo trì mô-đun nhanh chóng.</sub>
    </td>
  </tr>
</table>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./assets/ziro_env_kids_playroom.jpg" alt="ZIRO trong phòng trẻ nhỏ" width="100%"/><br/>
      <sub><b>An toàn cho trẻ nhỏ:</b> Vỏ nhựa ABS/PC bo tròn không góc cạnh sắc, giới hạn tốc độ 0.6 m/s.</sub>
    </td>
    <td width="50%" align="center">
      <img src="./assets/ziro_env_welcome_home.jpg" alt="ZIRO đón chủ nhân" width="100%"/><br/>
      <sub><b>Chủ động chào đón:</b> Nhận diện khuôn mặt cục bộ trên biên, tự di chuyển ra cửa đón gia chủ.</sub>
    </td>
  </tr>
</table>

---

## 3. Danh Mục Bản Vẽ 3D và Cấu Trúc Kho

| Thành phần | Đường dẫn | Mô tả chi tiết |
| :--- | :--- | :--- |
| **Trình xem 3D tương tác** | [`index.html`](./index.html) + [`ziro_3d_twin_meshes.js`](./ziro_3d_twin_meshes.js) | Trình xem WebGL2 100% độc lập (xoay 360°, X-Ray, tách lớp 224 khối, mô phỏng cân bằng) |
| **Bản vẽ lắp ráp STEP** | [`cad/ZIRO_Complete_Assembly.step`](./cad/ZIRO_Complete_Assembly.step) | Tệp chuẩn công nghiệp STEP (`6.3 MB`), gồm **224 khối đặc hợp lệ** (`0` lỗi hình học) |
| **Bản vẽ gốc FreeCAD** | [`cad/ZIRO_Complete_Assembly.FCStd`](./cad/ZIRO_Complete_Assembly.FCStd) | Tệp nguồn lắp ráp FreeCAD mở trực tiếp chỉnh sửa kích thước |
| **Lưới 3D STL từng cụm** | [`cad/stl/`](./cad/stl/) | 25 tệp `.stl` theo nhóm vật liệu — **xem xoay 3D trực tiếp ngay trên giao diện GitHub** |
| **Mã dựng CAD tham số** | [`cad/scripts/build_ziro_cad.py`](./cad/scripts/build_ziro_cad.py) | Mã nguồn Python dựng tự động toàn bộ bản vẽ 3D và kiểm tra giao cắt |
| **Lịch sử cải tiến thiết kế** | [`cad/scripts/revisions/`](./cad/scripts/revisions/) | Lưu trữ các phiên bản `v1 → v2 → v3 → hiện tại` thể hiện quá trình tối ưu DFM |
| **Báo cáo kiểm tra CAD** | [`cad/cad_audit_report.json`](./cad/cad_audit_report.json) | Kết quả kiểm tra tự động bao hình (`589 × 368 × 282 mm`) và tính hợp lệ B-Rep |
| **Tài liệu dự thi (PDF)** | [`docs/ZIRO_Slide_Gioi_Thieu_Du_An.pdf`](./docs/ZIRO_Slide_Gioi_Thieu_Du_An.pdf)<br>[`docs/ZIRO_Tai_Lieu_Gioi_Thieu_San_Pham.pdf`](./docs/ZIRO_Tai_Lieu_Gioi_Thieu_San_Pham.pdf) | Slide giới thiệu dự án (8 trang) và Tài liệu giới thiệu sản phẩm (2 trang A4) |

> **Xem nhanh chi tiết 3D trực tiếp trên GitHub:** Bạn có thể nhấn trực tiếp vào từng tệp trong thư mục [`cad/stl/`](./cad/stl/) như [`aluminum_cnc.stl`](./cad/stl/aluminum_cnc.stl) (khung & chân CNC), [`qdd_motors.stl`](./cad/stl/qdd_motors.stl) (cụm 6 động cơ QDD) hoặc [`shell_red.stl`](./cad/stl/shell_red.stl) (vỏ bo tròn) để xoay 3D ngay trên trình duyệt.

---

## 4. Thông Số Kỹ Thuật & Kiến Trúc Hệ Thống

### 4.1. Bảng thông số thiết kế chính

| Hạng mục | Thông số kỹ thuật thiết kế |
| :--- | :--- |
| **Kích thước lắp ráp (CAD)** | Cao `589 mm` (duỗi chân tối đa `~650 mm`) × Rộng `368 mm` × Sâu `282 mm` |
| **Khối lượng mục tiêu** | `8.5 – 9.5 kg` (pin và cụm truyền động đặt thấp nhằm hạ trọng tâm tự nhiên) |
| **Kết cấu khung & vỏ** | Khung chịu lực **Nhôm 6061 CNC** (ngàm double-shear) + Vỏ nhựa **ABS/PC** dày `3.5 mm` bo tròn |
| **Hệ truyền động** | **6× Động cơ QDD CAN FOC** (3 động cơ/chi: Hông – Gối – Bánh, bus `24V`) + **2× Phuộc lò xo Coilover** |
| **Bánh xe & khả năng vượt gờ** | Bánh cao su/PU đặc `Ø140 × 36 mm`, mâm nhôm CNC 6 chấu; leo gờ thảm `≤ 15 mm`; độ ồn `< 42 dB` |
| **Thị giác & định vị** | **1× Camera góc rộng (-20°)** đặt tại cằm (`130°–140° FOV`) + **LiDAR 2D LD19 360°** + **2× ToF chống rơi bậc** |
| **Hiển thị & tương tác** | Màn hình kính tràn mặt **IPS LCD ~10.5"** (`198 × 178 mm`, 60 FPS) • Mic Array • Loa `10W` • Cảm biến chạm 3 vùng |
| **Điều khiển phân tầng** | **Host AI:** Raspberry Pi 5 (8GB) + AI HAT+ (NPU Hailo-8L) ↔ **Slave cân bằng:** STM32 (`1 kHz`) + IMU 6 trục |
| **Nguồn & bảo mật vật lý** | Pack pin **6S2P Li-ion 21700** (`~200 Wh`, Smart BMS 30A, hoạt động `4–6 giờ`) • **Công tắc ngắt nguồn cứng Cam/Mic** |

### 4.2. Kiến trúc điều khiển phân tầng Host – Slave & Cơ chế An toàn

```mermaid
flowchart LR
    subgraph HOST["TẦNG HOST & EDGE AI (Raspberry Pi 5 + Hailo-8L)"]
        AI["Thị giác Wide-Cam & SLAM LiDAR LD19"]
        UI["Biểu cảm LCD 10.5 in (60 FPS) & Âm thanh"]
        HYBRID["AI Tiếng Việt Hybrid (Edge + Cloud)"]
        KILL["Công tắc ngắt cứng nguồn 5V Cam/Mic"]
    end

    subgraph LINK["LIÊN KẾT BẢO VỆ ĐỘC LẬP"]
        UART["UART-DMA + CRC-16\nWatchdog Timeout: 100 ms"]
    end

    subgraph SLAVE["TẦNG SLAVE THỜI GIAN THỰC (STM32 @ 1,000 Hz)"]
        CTRL["Cân bằng Cascade PID / LQR + IMU 6 trục"]
        QDD["6x Động cơ QDD CAN FOC (Bus 24V)\nHông • Gối • Bánh xe + 2x Phuộc Coilover"]
        SAFE["2x ToF chống rơi bậc & Smart BMS 30A"]
    end

    HOST <--> UART <--> SLAVE
```

- **An toàn chống ngã (Independent Watchdog 100 ms):** Vòng lặp cân bằng `1 kHz` trên STM32 hoạt động độc lập hoàn toàn với hệ điều hành Linux. Khi mất tín hiệu từ Host quá `100 ms`, Slave tự động hãm tốc về `0 m/s` và gập khớp gối hạ thấp trọng tâm đáp sàn an toàn.
- **Bảo vệ quyền riêng tư theo thiết kế:** Công tắc gạt cơ khí phía sau thân cắt trực tiếp đường cấp điện cho Camera và Micro (kèm đèn LED báo trạng thái), dữ liệu nhận diện khuôn mặt được xử lý cục bộ trên máy.

---

## 5. Quá Trình Tiến Hóa Thiết Kế (DFM Revisions)

| Phiên bản | Tệp lưu trữ | Nội dung cải tiến kỹ thuật |
| :--- | :--- | :--- |
| **v1** | [`build_ziro_cad_v1.py`](./cad/scripts/revisions/build_ziro_cad_v1.py) | Dựng khung hình học ban đầu, bố trí cụm 2 camera và xác định tỷ lệ đứng sàn |
| **v2** | [`build_ziro_cad_v2.py`](./cad/scripts/revisions/build_ziro_cad_v2.py) | Bổ sung kết cấu khung chịu lực nhôm CNC bên trong, bố trí pack pin 6S2P và bo mạch chủ |
| **v3** | [`build_ziro_cad_v3.py`](./cad/scripts/revisions/build_ziro_cad_v3.py) | Đồng bộ 6 động cơ QDD chung bus `24V`, bổ sung 2 phuộc Coilover gánh tải tĩnh |
| **Hiện tại** | [`build_ziro_cad.py`](./cad/scripts/build_ziro_cad.py) | Tối ưu cụm thị giác thành `1× Wide Cam (-20°)` + `2× ToF` tại cằm giúp mở rộng màn hình tràn mặt `~10.5"`, mở rộng lồng bảo vệ LiDAR, hoàn thiện 224 khối đặc hợp lệ 100% |

---

## 6. Hướng Dẫn Mở Bản Vẽ 3D Trên Máy Cá Nhân

- **Xem nhanh tương tác (không cần cài phần mềm):** Mở tệp [`index.html`](./index.html) bằng trình duyệt web bất kỳ (đảm bảo giữ cùng thư mục với [`ziro_3d_twin_meshes.js`](./ziro_3d_twin_meshes.js)).
- **Kiểm tra kích thước / cắt mặt cắt CAD:** Mở [`cad/ZIRO_Complete_Assembly.step`](./cad/ZIRO_Complete_Assembly.step) bằng **FreeCAD**, **SolidWorks**, **Autodesk Fusion**, **Siemens NX**, hoặc kéo-thả trực tiếp lên [Autodesk Viewer](https://viewer.autodesk.com).
- **Tái dựng mô hình tham số từ mã nguồn:** Chạy `freecadcmd cad/scripts/build_ziro_cad.py` với FreeCAD 1.0+.

---

<div align="center">
  <sub><b>ZIRO – Beyond, Beside.</b> Đội thi Ziro Tech • Học viện Công nghệ Bưu chính Viễn thông (PTIT) • P-Innovation 2027</sub>
</div>
