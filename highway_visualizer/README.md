# CT-Verse Highway Radar Visualizer · AWR2944PEVM

Ứng dụng Web Zero-Build (ES Modules + WebGL 3D + 2D BEV) giám sát lưu lượng giao thông **4 làn đường cao tốc** theo thời gian thực cho cảm biến radar TI **AWR2944PEVM** (`77 GHz`).

Zero-build real-time **4-lane highway traffic radar operations monitor** for the TI **AWR2944PEVM** (`77 GHz`), featuring synchronized 3D WebGL highway view, 2D Bird's-Eye View (BEV), lane speed analytics, and live hardware UART ingestion.

---

## 1. Khởi chạy nhanh / Quick Start

Yêu cầu trình duyệt hiện đại (Chrome / Microsoft Edge để dùng Web Serial). Không cần `npm install` hay build step:

```bash
cd highway_visualizer
npm run dev
# hoặc / or:
python -m http.server 8080
```

Mở trình duyệt tại `http://localhost:8080`. Ứng dụng tự động chạy nguồn **`Mock AWR2944P UART` (20 Hz)** với các luồng packet nhị phân chuẩn TI (`magicWord`, 40B header `platform = 0x2944`, padding 32B, TLV 1/6/7/9) đi qua đầy đủ chuỗi `PacketSyncBuffer -> TLVParser -> HighwayTracker`.

---

## 2. Nguồn dữ liệu / Data Sources (Mock vs AWR2944PEVM Hardware)

| Nguồn / Source | Mô tả / Description | Thông số / Parameters |
|---|---|---|
| **Mock AWR2944P UART** | Mặc định khi mở trang. Mô phỏng 4 làn xe (Sedan, SUV, Truck, Motorcycle) theo 4 kịch bản (`Normal`, `Rush Hour`, `Overspeed`, `Mixed Vehicles`). | `20 FPS` · Binary UART framing |
| **WebSerial · Data UART** | Kết nối trực tiếp **AWR2944PEVM** qua USB-UART trên Chrome/Edge (`localhost` hoặc `https://`). | **Data UART**: `3,125,000` baud (`UARTB`)<br>**CLI UART**: `115,200` baud (`UARTA`) |
| **WebSocket Bridge** | Nhận luồng nhị phân từ gateway LAN / Raspberry Pi / Python bridge. | Mặc định `ws://127.0.0.1:8081` |
| **Replay · `.bin` / `.json`** | Phát lại log `.bin` đã ghi (bằng nút **● Record .bin**) hoặc bản ghi `.json` kèm tua/bước từng frame (`-1`, `+1`, `0.25×`–`4×`). | Seek & step-by-step playback |

### Kết nối phần cứng thật / Real AWR2944PEVM Setup

1. Cắm board AWR2944PEVM và chọn nguồn **`WebSerial · Data UART (3.125M)`**.
2. Nhấn **`Connect Data UART (3.125M)`** và chọn cổng **Data COM** (mặc định `3,125,000` baud, 8-N-1; có thể đổi baud trong **⚙ Settings**).
3. Nhấn **`Send .cfg`** (trên toolbar hoặc trong **⚙ Settings**) để chọn file cấu hình `.cfg` — ứng dụng sẽ mở cổng **CLI COM** (`115,200` baud) và nạp tuần tự từng lệnh cấu hình lên radar.

---

## 3. Quy ước tọa độ & làn đường / Coordinate & Lane Conventions

- **Hệ trục Radar & Đường (Z-up right-handed):**
  - `+X`: sang phải (vuông góc trục đường, m)
  - `+Y`: hướng dọc theo mặt đường cao tốc ra xa radar (`5 m .. 160 m`)
  - `+Z`: hướng lên trên (m); mặt đường tại `z = 0`, radar gắn trên giá/cột tại `(0, 0, radarMountHeight)` (mặc định `5.5 m`).
- **Tốc độ Doppler hướng kính (`Vr`):**
  - `Vr < 0`: xe **đang tiến lại gần radar (`↓ Approaching`)**
  - `Vr > 0`: xe **đang đi ra xa radar (`↑ Receding`)**
  - `HighwayTracker` hiệu chỉnh góc phương vị/góc ngẩng để tính tốc độ thực dọc làn (`km/h`) và đánh dấu `Overspeed` khi vượt ngưỡng `Speed Limit (km/h)` (mặc định `100 km/h`).
- **2 chế độ bố trí 4 làn (chỉnh trong ⚙ Settings):**
  - **`2+2 Bidirectional`** *(mặc định)*: `L1`, `L2` bên trái dải phân cách (`↓ Approaching`); `L3`, `L4` bên phải (`↑ Receding`), dải phân cách rộng `1.5 m`.
  - **`4-Lane One-Way`**: 4 làn liền kề `L1..L4` cùng một hướng (`Approaching` hoặc `Receding`).

---

## 4. Phím tắt & Thao tác / Controls & Shortcuts

- **Click Lane Card (`L1`..`L4`)**: Lọc bảng xe theo làn.
- **Click xe trên 3D, 2D BEV hoặc bảng Telemetry**: Focus camera 3D & highlight xe đang chọn.
- **Kéo thanh chia giữa 3D và 2D BEV**: Điều chỉnh tỷ lệ Split View.
- **Phím tắt**: `Space` (Play/Pause), `1` (ISO), `2` (Top), `3` (Gantry), `Esc` (Đóng Settings).

---

## 5. Kiểm thử / Verification Tests

```bash
cd highway_visualizer
npm test
# Chạy tuần tự:
# node tests/test_protocol.js
# node tests/test_tracker.js
# node tests/test_e2e.js
```
