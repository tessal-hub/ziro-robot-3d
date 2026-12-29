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

- **Xem trực tiếp trên trình duyệt:** Mở ngay **[https://tessal-hub.github.io/ziro-robot-3d/](https://tessal-hub.github.io/ziro-robot-3d/)** *(hoặc mở thẳng tab đo kiểm LQR tại **[#lab](https://tessal-hub.github.io/ziro-robot-3d/#lab)**)* trên máy tính hoặc điện thoại.
- **Xem trực tiếp trên máy cá nhân:** Tải kho về máy và nhấp đúp mở tệp [`index.html`](./index.html) bằng Chrome / Edge / Firefox.
- **Các tính năng tương tác hỗ trợ Ban Giám khảo kiểm tra thiết kế & sửa tham số tại chỗ:**
  - **Xoay 360°, phóng to/thu nhỏ, chọn góc nhìn nhanh:** *Góc 3/4*, *X-Ray Nội Thất*, *Khớp Chân IK*, *Mặt Sau*.
  - **Chế độ X-Ray (`[X]`) & Thanh Tách Lớp (`[5]`):** Quan sát toàn bộ kết cấu bên trong gồm khung nhôm CNC, pack pin 6S2P, Raspberry Pi 5 + AI HAT+, mạch điều khiển STM32 và hệ truyền động 6 động cơ QDD.
  - **Nhấp chọn trực tiếp lên từng chi tiết 3D:** Tự động làm nổi bật và hiển thị vai trò kỹ thuật của từng cụm linh kiện.
  - **Sửa tham số LQR tại chỗ & Đo kiểm Trường hợp sai (`[L]`):** Chỉnh trực tiếp lực xô (`5–65 N`), khối lượng thân (`5–15 kg`), trần mô-men QDD (`3–12 N·m`), hệ số `K_θ`, `K_ω` và độ cao trọng tâm IK (`-105..+55 mm`) để kiểm chứng ngưỡng bão hòa/trượt ngã vật lý, chạy lô đo `N = 12` mẫu ở `1.000 Hz` và xuất báo cáo `.CSV`.
  - **Mô phỏng cân bằng & cơ chế an toàn:** Thử tác động lực xô (`[1]`/`[Q]`), dựng dậy sau khi thử ngã (`[R]`), leo gờ 15 mm (`[2]`), mất kết nối Host > 100 ms tự hạ thân an toàn (`[3]`) và công tắc ngắt nguồn cứng Camera/Micro (`[Space]`).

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

### 4.3. Bảng Số Đo Động Lực Học 1.000 Hz & Phân Tích Trường Hợp Sai (`N = 12` mẫu chuẩn)

Bộ giải vi phân con lắc ngược 2 bậc tự do kết hợp giới hạn bão hòa dòng QDD (`τ_max`), suy giảm mô-men theo tốc độ (`Back-EMF 24V`) và giới hạn ma sát lốp cao su PU (`μ = 1.02`) được tích hợp trực tiếp trong tab **Tham số & Số đo (`#lab`)** của [`index.html`](./index.html) (khối hằng số `DEFAULT_LQR_PARAMS` và hàm `stepBalanceCore1kHz`):

| Mẫu | Kịch bản kiểm thử | Tham số đầu vào (`F`, `m_thân`, `H`, `τ_max`, `K_θ / K_ω`) | Góc nghiêng đỉnh | Mô-men QDD đỉnh | Thời gian ổn định | Kết quả & Chẩn đoán kỹ thuật |
| :-: | :--- | :--- | --: | --: | --: | :--- |
| 1 | Xô chuẩn tới trước | `+38 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `15.4°` | `6.28 N·m` | `1.75 s` | **Đạt** (Trong giới hạn thiết kế `±20°`) |
| 2 | Xô chuẩn lùi sau | `-38 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `15.4°` | `6.28 N·m` | `1.75 s` | **Đạt** (Đối xứng tiến/lùi) |
| 3 | Xô nhẹ sinh hoạt | `+25 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `9.7°` | `4.14 N·m` | `1.54 s` | **Đạt** (Chưa chạm vùng bão hòa) |
| 4 | Xô sát ngưỡng đứng chuẩn | `+40 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `18.8°` | `6.14 N·m` | `1.88 s` | **Đạt** (Biên an toàn trước điểm ngã `42 N`) |
| 5 | **Trường hợp sai #1:** Quá lực xô ở thế đứng cao | `+44 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `82.6°` *(Ngã)* | `5.85 N·m` | — | **Sai / Ngã:** Xung lực vượt ngưỡng bám sàn & điểm bắt kịp trọng tâm (Capture Point `26.5°`) |
| 6 | **Trường hợp sai #2:** Xung lực va chạm mạnh | `+52 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · `285 / 66` | `82.6°` *(Ngã)* | `5.28 N·m` | — | **Sai / Ngã:** Bão hòa Back-EMF 24V khi bánh tăng tốc đuổi theo trọng tâm |
| 7 | **Kiểm chứng khớp chân IK:** Hạ trọng tâm `-90 mm` đỡ lực lớn | `+46 N` · `7.4 kg` · **`499 mm`** · `9.0 N·m` · `285 / 66` | `14.5°` | `5.71 N·m` | `1.79 s` | **Đạt** *(Chứng minh vai trò gập khớp hông/gối QDD giúp tăng ngưỡng chịu xô từ `41 N` lên `> 50 N`)* |
| 8 | **Trường hợp sai #3:** Duỗi cao chân `+55 mm` chịu xô | `+42 N` · `7.4 kg` · **`644 mm`** · `9.0 N·m` · `285 / 66` | `83.5°` *(Ngã)* | `5.99 N·m` | — | **Sai / Ngã:** Cánh tay đòn trọng tâm dài làm tăng mô-men lật trọng trường |
| 9 | **Trường hợp sai #4:** Dùng động cơ mô-men nhỏ (`4.0 N·m`) | `+38 N` · `7.4 kg` · `589 mm` · **`4.0 N·m`** · `285 / 66` | `82.6°` *(Ngã)* | `2.79 N·m` | — | **Sai / Ngã:** Cắt phẳng mô-men QDD sớm (lý giải việc chọn QDD đỉnh `7.5–9.0 N·m`) |
| 10 | **Trường hợp sai #5:** Hệ số độ cứng góc thấp (`K_θ = 160`) | `+38 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · **`160 / 66`** | `82.6°` *(Ngã)* | `6.28 N·m` | — | **Sai / Ngã:** Thiếu độ cứng phản hồi góc so với mô-men lật `m·g·h·sin(θ)` |
| 11 | **Trường hợp sai #6:** Thiếu giảm chấn góc (`K_ω = 16`) | `+38 N` · `7.4 kg` · `589 mm` · `9.0 N·m` · **`285 / 16`** | `82.6°` *(Ngã)* | `2.82 N·m` | — | **Sai / Ngã:** Vọt lố vận tốc góc, mất ổn định pha |
| 12 | **Trường hợp sai #7:** Quá tải khối lượng thân (`13.5 kg`) | `+44 N` · **`13.5 kg`** · `589 mm` · `9.0 N·m` · `285 / 66` | `14.8°` | `6.91 N·m` | `2.74 s` | **Sai:** Quán tính lớn gây dao động kéo dài `> 2.6 s` chưa tắt hẳn |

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
