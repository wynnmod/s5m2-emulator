# Panasonic LUMIX DC-S5M2 V3.7 — 編解碼硬體接線實證成果與 QEMU 模擬器更新建議

> **文件定位**：本文件彙整我們在 **DC-S5M2 V3.7** 韌體靜態逆向（`06_compress_pr`、`09_postboot3_r`、`13_postboot3_rw`）與 QEMU 實機驗證（前期 `.HSP`/`.MP4` 驗片研究 + **P0 → P1 → P2** 三輪實作與獨立驗收）的完整資料。  
> 為方便維護者審閱與分階段採納，全文刻意將 **「第一部分：我們已完成並驗證的研究成果」** 與 **「第二部分：給 QEMU 模擬器程式碼的更新建議」** 明確分開。本文件僅包含逆向規格與測試證據，不含任何原廠韌體二進位檔。

---

## 白話說明與我們的意圖 / Plain-Language Overview & Intent

### 白話解釋（給非編解碼專長的讀者或維護者）
原本的 `s5m2-emulator` 已經能把未修改的原廠 V3.7 相機開機、操作選單與瀏覽靜態照片，但缺少相機內部的「影片資料搬運工（`CODEC_DECOMP`）」與「影片解碼晶片（`CODEC_GRIFFON`）」。因此當原廠相簿嘗試播放 SD 卡上的 MP4 影片時，會依序卡在三個關卡：
1. **搬運工缺席（P0 解決）**：韌體把影片壓縮資料交給 `DECOMP` 搬往解碼區，苦等 1 秒沒收到「搬完了」通知（SPI 341）就放棄關閉。
2. **解碼前門無回應（P1 解決）**：`GRIFFON0 Sub1` 負責讀影片片頭規格，沒收到非同步完成回報（SPI 350）就不會進真正解碼。
3. **沒真的畫出畫面 + 隱藏的 JPEG 快取舊 Bug（P2 解決）**：我們在 `GRIFFON0 Sub0` 接上可選的 `libavcodec` 把 H.264 真的解成 NV12 像素寫回記憶體，並發送 SPI 349；過程中還抓出 `s5m2-jpeg.c` 未清零單次觸發位元導致影片快取重編碼回報 `IM_JPEG_Close() ercd = -43`（OSD `0x69`）的既有缺陷。補齊後，**未修改的原廠 V3.7 相簿已成功顯示真實解碼的全彩 1920×1080 H.264 影片畫面**。

### 我們的意圖 / Intent
1. **補齊 `s5m2-emulator` 影片回放與編解碼研究基礎**：讓社群能在不改動任何原廠韌體的前提下，於 QEMU 內穩定觀測與重現 S5M2 VCL 影片解碼管線。
2. **零侵入、不破壞既有功能與建置環境**：
   - `CODEC_DECOMP`（Ch5/Ch6）直接掛在既有 `S5M2Stu` 區塊內，不重疊 MMIO、100% 保留既有 Ch3 LDCHA 行為。
   - `libavcodec` / `libavutil` 採條件式偵測（`required: false`），沒有安裝 FFmpeg 開發套件的環境仍可零錯誤、零警告編譯。
3. **成果與程式碼建議解耦**：將「已驗證的硬體規格與實機結果」和「建議上游如何拆批合入或後續擴充」清楚分開，方便原作者（`wynnmod`）與社群按需 review 或拆分 PR。

---

# 第一部分：我們已完成並驗證的研究與實機成果（Verified Results）

## 1. 階段里程碑總覽（前期研究 + P0 → P1 → P2）

| 階段 | 範圍 | 已驗證實測成果 |
| :--- | :--- | :--- |
| **前期逆向** | `.HSP` 靜態 HEVC 與 `.MP4`/`.MOV` 驗片機制 | 1. 驗證 3 份原生 DC-S5 `.HSP` 樣本，並反編譯證實 V3.7 `06_compress_pr` 內 11 支 `SDP_*` 函式（`0x11CF41500..0x11CF41780`）皆為 `dummy_temp.c` 空殼（固定回傳 `3`），確認未改韌體播 `.HSP` 在軟體層即被擋下。<br>2. 完整破譯原廠 V3.7 `.MP4`/`.MOV` **6 道強制驗片規則**，製作 100% 通過驗片的測試 SD 卡 `mp4-test.raw`。<br>3. 從執行期 GIC 分派表（`PA 0x4178B10F8`）撈齊全機 **19 組 VCL 硬體中斷**。 |
| **P0** | `CODEC_DECOMP` Ch5/Ch6 + `GRIFFON0..2` 骨架 | 實作 36-bit 位元流 DMA 搬運（SPI 341/342）與 `GRIFFON0..2` 暫存器骨架（SPI 349..357、自動清零與 W1C）；實機跨越 1000 ms DMA 逾時並進入 `GRIFFON_sub1_dec`（`0x11F480C80`）。 |
| **P1** | Sub1/Sub0 靜態反編譯 + Sub1 非同步握手 | 剖析 `09_postboot3_r.elf` 鎖定 Sub1/Sub0 握手與競態條件；實作 per-core 200 µs `QEMUTimer` 非同步發送 SPI 350；實機命中 SPI 350 ISR（`0x11F5AB310`）、W1C 過關，正式進入 `GRIFFON_sub0_dec`（`0x11F480210`）與 `+0x4004`（`SUB0_CMD_GO`），並鎖定真實 `Y_OUT`/`UV_OUT` 暫存器與 NV12 `stride = 2560`。 |
| **P2** | 原生 `libavcodec` 解碼 + Sub0 SPI 349 + 相簿實機出圖 | 於 `s5m2-griffon.c` 接上原生 `libavcodec` 解碼、動態 Sub1 標頭回報、安全邊界 NV12/10-bit DDR 寫回與 200 µs `sub0_timer`（SPI 349）；定位並修復 `s5m2-jpeg.c` 單次觸發位元殘留缺陷；**未修改的原廠 V3.7 相簿成功顯示全彩 1920×1080 H.264 畫面（`OSD=0x0`）**。 |

---

## 2. 已實機貫通之原廠 V3.7 影片播放完整管線

```text
SD 卡 (mp4-test.raw / P1000003.MP4, 1920×1080 H.264)
  → CODEC_DECOMP Ch5 (0x17160380, 36-bit DMA 65,349 B H.264 IDR, GIC SPI 341)
  → CODEC_GRIFFON0 Sub1 (0x17100000, 動態標頭解析, 200 µs QEMUTimer → GIC SPI 350)
  → CODEC_GRIFFON0 Sub0 (0x17100000, libavcodec H.264→NV12 寫入 Y_OUT/UV_OUT, 200 µs QEMUTimer → GIC SPI 349)
  → RSZ (縮放)
  → IM_JPEG Enc (影片縮圖/快取重編碼 — 經 s5m2-jpeg.c 修復後不再報 ercd = -43)
  → IM_JPEG Dec (相簿顯示解碼)
  → RSZ (960×540)
  → IM_DISP Ch1 (原廠 V3.7 LCD 輸出)
```

### P2 實機量化驗證數據
- **原廠相簿實機出圖**：`P1000003.MP4` 於相簿預覽頁（`0x3001`，`100-0003 3/4 1s 48kHz/16bit`，`OSD=0x0`）與播放態（`0x3003`，含停止圖示與 `00:00:00 ———— 00:00:00` 進度條）皆清晰呈現 6 色條、`00:00:00.000` 時間碼、彩虹斜線與棋盤格。
- **像素比對精度**：6 色條區域平均 RGB MAE = **`14.79 / 255`**（最大單通道差 `18.00`，屬預期內 limited-range / full-range 色域轉換差異）。
- **GDB 中斷實證**：Thread 3 真實命中 `0x11f5ab2e0`，暫存器 `x0 = 0x17d`（INTID 381 = GIC **SPI 349**），執行 `bl 0x11f7c4130`，W1C 錯誤旗標 `DAT_121FFDF98` / `DAT_121FFDFB8` 全程為 `0`。
- **自動化測試**：`codec-decomp-griffon.py`（含真實 64×64 H.264 → NV12 像素寫回與 SPI 349/350 驗證）、`isp-registers.py`（含 `STU/LDCHA` Ch3）、`jpeg-encode.py`、`smoke.sh`、`uart_test.sh` 全數 PASS。

### 誠實揭露之目前邊界（非隱瞞項目）
1. **HEVC 10-bit（`P1000002.MP4` / `P1000004.MOV`）**：實機在相簿介面顯示 `1s --------` 與 `"This motion image cannot be played"`（OSD `0x69`），在進入 `CODEC_DECOMP` / `CODEC_GRIFFON` 硬體之前即遭韌體上層攔截，尚未走到硬體解碼階段。
2. **多影格連續動態播放**：P2 已驗證首幀完整解碼、相簿預覽（`0x3001`）與切入播放態（`0x3003`），多影格連續推進與音訊時脈同步尚未實作。

---

## 3. S5M2 VCL 四核心硬體架構與 PMU / CHIPTOP / GIC 中斷實證表

### 3.1 四核心總覽
| 模組名稱 | 韌體 BootManager | MMIO 範圍 | PMU PD ID | GIC INTID（SPI） | 實測狀態 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`CODEC_DECOMP`**（與 `S5M2Stu`/LDCHA 共用基底） | `VclDecompCodecBootManager` (`0x11F570FC0`) | `0x17160000..0x17160FFF` | `0x1C` / `0x1D` | `0x174..0x176`（**SPI 340..342**） | Ch3 為 LDCHA/STU，Ch5/6 為影片位元流 36-bit DMA；**實測通過** |
| **`CODEC_GRIFFON`** (`HEVC_AVC0..2`) | `VclGriffonBootManager` (`0x11F588E00`) | `0x17100000` / `0x17110000` / `0x17120000` | `0x15` / `0x16` / `0x17` | `0x17D..0x185`（**SPI 349..357**） | 主影片 H.264 / 10-bit HEVC 雙子引擎核心；**實測 H.264 出圖通過** |
| **`CODEC_TIGA`** (`GAIACDC`) | `VclTigaBootManager` (`0x11F59E730` / `0x11F59EBC0`) | `0x17140000..0x17150200` | `0x18` (`PD24`) | `0x177..0x17B`（**SPI 343..347**） | 獨立編解碼核心（`.HSP` 靜態 HEVC 掛於 `StcCodecIfDecStlVcl`）；已完成靜態地圖 |
| **`CODEC_ASURA`** | `VclAsuraBootManager` (`0x11F593C10`) | 待測 | — | `0x1A0`（**SPI 384**） | Apple ProRes 專用核心（見第二部分 `S5M2_NUM_SPI` 建議） |

### 3.2 PMU 電源域與 CHIPTOP（基底 `0x0D150000`）
| 模組 | PMU PD (`0x11D51CE90`) | CHIPTOP 時脈 | CHIPTOP 軟重置 | CHIPTOP 核心重置 | 對應函式（`06_compress_pr`） |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`GRIFFON0`** | `0x15` (`PD21`) | `0x0D152008` | `0x0D1520D0` | `0x0D150348` | freq `0x11CE232A0` / en `0x11CE23740` / rst `0x11CE22F20` / core `0x11CE24090` |
| **`GRIFFON1`** | `0x16` (`PD22`) | `0x0D152008` | `0x0D1520D0` | `0x0D150348` | freq `0x11CE23330` / en `0x11CE23780` / rst `0x11CE22F80` / core `0x11CE240C0` |
| **`GRIFFON2`** | `0x17` (`PD23`) | `0x0D152008` | `0x0D1520D4` | `0x0D150348` | freq `0x11CE233C0` / en `0x11CE237C0` / rst `0x11CE22FE0` / core `0x11CE240F0` |
| **`CODEC_TIGA`** | `0x18` (`PD24`) | `0x0D15202C` | `0x0D1520E4` | `0x0D150348` (`0x1000`) | en `0x11CE23800` / rel `0x11CE23040` / dis `0x11CE23200` / core `0x11CE24120` |
| **`CODEC_DECOMP`** | `0x1C` / `0x1D` | `0x0D152024`, `0x0D152034` | `0x0D1520C0`, `0x0D1520DC` | — | rel `0x11CE230B0` / bus router `0x11CE24450..0x11CE24610` |

### 3.3 19 組執行期驗證之 VCL 硬體 GIC 中斷表
來源：`0x10FAABF40`（448 組 GIC 描述表）與執行期 `PA 0x4178B10F8` 分派表：

| GIC INTID | **GIC SPI** | 跳板 | ISR (`09_postboot3_r`) | VCL Event Flag | VCL Slot | 對應硬體模組與用途 |
| :---: | :---: | :--- | :--- | :---: | :---: | :--- |
| `0x174` (372) | **340** | `0x11D3B3C50` | `0x11F5AB2B0` | `0x00040000` (bit 18) | `16` | `CODEC_DECOMP` IRQ #0 |
| `0x175` (373) | **341** | `0x11D3B3C40` | `0x11F5AB2C0` | `0x00080000` (bit 19) | `19` | **`CODEC_DECOMP` Ch5 DMA 完成（實測主通道）** |
| `0x176` (374) | **342** | `0x11D3B3C30` | `0x11F5AB2D0` | `0x00100000` (bit 20) | `20` | `CODEC_DECOMP` Ch6 DMA 完成 |
| `0x177..0x17B` | **343..347** | `0x11D3B3C20..BE0` | `0x11F5AB4E0..520` | TIGA/UME | — | `CODEC_TIGA` IRQ #0..#4 |
| `0x17D` (381) | **349** | `0x11D3B3BD0` | `0x11F5AB2E0` | `0x00000020` (bit 5) | `5` | **`GRIFFON0` Sub0**（清 `+0x0084` via `0x11F7C4130(0)`） |
| `0x17E` (382) | **350** | `0x11D3B3BC0` | `0x11F5AB310` | `0x00000040` (bit 6) | `6` | **`GRIFFON0` Sub1**（清 `+0x00E4` via `0x11F7C4150(0)`） |
| `0x17F` (383) | **351** | `0x11D3B3BB0` | `0x11F5AB340` | `0x00000080` (bit 7) | `7` | `GRIFFON0` Aux（`0x11F7C4110(0)`） |
| `0x180..0x182` | **352..354** | `0x11D3B3BA0..B80` | `0x11F5AB370..3D0` | bits 8..10 | `8..10` | `GRIFFON1` Sub0 / Sub1 / Aux |
| `0x183..0x185` | **355..357** | `0x11D3B3B70..B50` | `0x11F5AB400..460` | bits 11..13 | `11..13` | `GRIFFON2` Sub0 / Sub1 / Aux |
| `0x1A0` (416) | **384** | `0x11D3B3A60` | `0x11F5AB490 → 0x11F524B90` | ASURA | — | `CODEC_ASURA`（ProRes） |

---

## 4. `CODEC_DECOMP`、`CODEC_GRIFFON`、`CODEC_TIGA` 與原廠驗片規則規格

### 4.1 `CODEC_DECOMP`（`0x17160000..0x17160FFF`）
- **通道劃分**：Ch3（`0x098`, `0x300..0x31C`, `0x600`, `0x800..0x918`）= `S5M2Stu`/LDCHA；**Ch5**（`0x100`, `0x118`, `0x380..0x39C`, SPI 341）與 **Ch6**（`0x140`, `0x158`, `0x3C0..0x3DC`, SPI 342）= 影片位元流 DMA。
- **36-bit 位址與長度公式**：
  ```c
  uint64_t src_pa = (((uint64_t)((reg_addr_hi >> 4)  & 0xFF)) << 28) | (reg_src_lo & 0x0FFFFFFFULL);
  uint64_t dst_pa = (((uint64_t)((reg_addr_hi >> 12) & 0xFF)) << 28) | (reg_dst_lo & 0x0FFFFFFFULL);
  uint32_t len    = (reg_len24 & 0x00FFFFFFU) ? (reg_len24 & 0x00FFFFFFU) : 0x10000U;
  ```
- 完成時必須將 `CTRL` bit 0 清零、寫入 `XFER_CNT = len`（`fn_11F45CE40` 檢查不符即報 `-0x34FFFFFC`）、非 RAM 範圍寫 `ERR = 1` 且 `XFER_CNT = 0`，成功後拉升對應 SPI 341 / 342。

### 4.2 `CODEC_GRIFFON0..2`（`0x17100000` / `0x17110000` / `0x17120000`）
- **Top 控制與中斷**：
  - `+0x0008` bit 1 與 `+0x00A8` bit 0：Auto-Clear 重置／沖刷觸發（須同步取消待發 `QEMUTimer`）。
  - `+0x0018`：Active-Low `CLK_GATE`；`+0x001C`：`TOP_IRQ_EN`；`+0x0080`/`+0x00E0`：Sub0/Sub1 IRQ Mask。
  - `+0x0084` / `+0x00E4`：W1C 中斷狀態（ISR 最多輪詢 10 次確認清零，否則設 `DAT_121FFDF98` / `DAT_121FFDFB8`）。
- **Sub1（`+0x8004` `SUB1_CMD_GO`）非同步握手與標頭回報**：
  - `FUN_11F7CB4A0` 寫入 `+0x8004` 後會緊接呼叫 `FUN_11F7DE670` 清零軟體快取，故必須透過 `QEMUTimer`（200 µs）非同步拉升 SPI 350/353/356。
  - 動態依真實解碼結果填寫 `+0x8104`（寬高／bit depth）、`+0x813C = 0`（progressive mode）與 `+0x8014`/`+0x4014` `BIT(21)`、`+0x85B0`/`+0x85B8` 消耗位元組數。
- **Sub0（`+0x4004` `SUB0_CMD_GO`）像素寫回與非同步完成**：
  - `Y_OUT = ((reg[+0x0070] & 0x7) << 32) | reg[+0x0020]`（實測 `0x48ba87d00`）。
  - `UV_OUT = (((reg[+0x0070] >> 4) & 0x7) << 32) | reg[+0x0024]`（實測 `0x48bd2fd00`）。
  - 行跨距：`stride = (reg[+0x0038] & 0xFFFF) * 64`（1920×1080 實測為 `2560` bytes，`UV - Y = 0x2A8000 = 2560 × 1088`）。寫入 Y 平面時須對 `y_rows` 做安全邊界鉗制，避免垂直 padding 覆寫緊鄰的 `UV_OUT`。
  - 與 Sub1 相同，須透過 200 µs `sub0_timer` 非同步送出 SPI 349/352/355，避開 `FUN_11F7C8C50` → `FUN_11F7DE650` 快取歸零競態。

### 4.3 `CODEC_TIGA` 靜態地圖與原廠 `.MP4`/`.MOV` 六道驗片規則
- **`CODEC_TIGA`（`0x17140000..0x17150200`）**：DDR 工作區 `0x4239E0000`（4 KiB）；`StcCodecIfDecStlVcl::start`（`0x11F5E6010`）像素上限 `width × height <= 0x1900000`（26.2MP，涵蓋 24MP `.HSP`）；SPI 343..347。
- **原廠 V3.7 `.MP4`/`.MOV` 6 道強制規則**：
  1. `ftyp` 精確 24 bytes（`mp42` + `minor=1` + `mp42hvc1`/`mp42avc1`，或 `qt  ` + `0x20110700` + `qt  pana`）。
  2. `moov/udta/PANA` 版本白名單：`udta[0x10..0x11] ∈ 0xA001..0xA01E`、`udta[0x12]=0x10`、`udta[0x14..0x17]=0x78`。
  3. 時間基準白名單：視訊 `mdhd.timescale ∈ {24000, 48000, 90000, 100000, 120000, 180000, 200000, 240000, 360000}`（`stts.sample_delta ∈ {1000, 1001, 3003, 3600, 15000, 15015}`、`elst=1`）；音訊 `48000 Hz`。
  4. HEVC `hvcC` 固定 3 組 NAL Array（`libx265` 須加 `no-info=1` 移除第 4 組 SEI）。
  5. `stbl` 子箱順序固定：`stsd → stts → [ctts] → stsc → stsz → stco/co64`（`stss` 置於 `stco` 後）。
  6. `PANA` 延伸 Sub-table 必含有效 EXIF `APP1`（`SOI + APP1 ("Exif\0\0"...)` + 尾端補零）。

---

# 第二部分：給 QEMU 模擬器程式碼的更新建議（Separated Code Update Proposals）

> 本節明確將**對 `s5m2-emulator` 程式碼庫的修改建議**與上述研究成果分開，並按「風險由低到高、相依性由少到多」拆為四組模組化提案。前三組已實作並測試通過於 `feat/codec-decomp-griffon` 分支（亦可依維護者偏好拆分為獨立 PR）；第四組為建議後續再開工的擴充項目。

## 建議 1（獨立小修／零外部相依 — 已拆出至獨立 PR #6）：補齊 `s5m2-jpeg.c` 解碼後 `J_DMA_COMMAND` 位元對稱清零
- **目標檔案**：`emulator/qemu/s5m2-jpeg.c`（僅 `+2` 行，已依維護者建議拆至獨立 PR `wynnmod/s5m2-emulator#6`，不混入本視訊編解碼分支）
- **原因與效果**：我們在舊版基底（`ff6f8f5`）實測影片快取重編碼時曾踩到殘留 DMA 觸發位元導致 `IM_JPEG_Close() Error : ercd = -43`（OSD `0x69`）；新版 `416af33` 已在 `jpeg_encode()` 與 reset 清除 `J_INPUT`/`J_OUTPUT` 之 `J_DMA_COMMAND`（並於 `jpeg-encode.py` 明確保留 `J_COMMAND[0]` 供連續編碼重用），但 `jpeg_decode()` 完成後尚未對稱清除 `J_DMA_COMMAND`。補上這 2 行可避免解碼完成後的 RMW 設定誤觸發下一輪編／解碼。

## 建議 2（核心硬體模型／零外部相依 — 已納入本分支）：加入 `CODEC_DECOMP` Ch5/Ch6 與 `CODEC_GRIFFON0..2`
- **目標檔案**：
  - `emulator/qemu/s5m2-decomp.{h,c}`：直接委派於 `s5m2.c` 既有 `S5M2Stu`（`0x17160000`），避免疊加 MMIO、完整保留 Ch3 LDCHA。
  - `emulator/qemu/s5m2-griffon.{h,c}`：實作 3 核心暫存器、Auto-Clear、W1C、per-core `QEMUTimer`（Sub1 SPI 350/353/356 與 Sub0 SPI 349/352/355），並嚴格將解碼結果綁定至當次請求（成功 `0x0000`／無效或空輸入 `0x2500`／無輸出影格 `0x2600`／無 FFmpeg 後端 `0x2700`，失敗時清零標頭暫存器且絕不寫回舊畫面）。
  - `emulator/qemu/s5m2.c`：接線 `s5m2_decomp_*` 與 `s5m2_griffon_init`（GIC SPI 340..342、349..357）。
  - `emulator/tests/codec-decomp-griffon.py`：新增獨立 QTest 自動化回歸測試，支援 macOS `otool -L` / Linux `ldd` 跨平台偵測與 `--backend {auto,ffmpeg,none}` / `--require-ffmpeg`，涵蓋「有效幀後接空／全零／無 slice 輸入」與「無 FFmpeg 後端」回歸測試。
- **設計考量**：所有 FFmpeg 指標於 `s5m2-griffon.h` 採 `void *` 不透明指標，確保 `s5m2.c` 完全不引入 FFmpeg 標頭檔。

## 建議 3（可選解碼後端／條件式編譯 — 已納入本分支）：`emulator/build.sh` 可選偵測 `libavcodec` / `libavutil`
- **目標檔案**：`emulator/build.sh`、`emulator/qemu/s5m2-griffon.c`（`#ifdef S5M2_HAVE_FFMPEG`）
- **設計考量**：
  - 於 `meson.build` 使用 `dependency('libavcodec', required: false)` 與 `dependency('libavutil', required: false)`。
  - 編譯環境有安裝 `libavcodec-dev` / `libavutil-dev` 時自動加入 `-DS5M2_HAVE_FFMPEG=1`，啟用真實 H.264/HEVC → NV12 解碼；若無安裝（如原本最小化容器或 macOS 未裝 FFmpeg），則安全退回無 FFmpeg 編譯，不破壞現有建置流程與 CI。

## 建議 4（未來後續擴充建議 — 刻意未混入本分支）
以下項目屬於後續獨立主題，建議維持各自獨立 PR，不與本次基礎接線混雜：
1. **擴充 `S5M2_NUM_SPI` 至 `>= 416`**（`emulator/qemu/s5m2.c`）：目前上限 `384`（SPI `0..383`）已涵蓋 `DECOMP`/`TIGA`/`GRIFFON`，待日後開發 `CODEC_ASURA`（ProRes，SPI `384` / INTID `0x1A0`）時再調大。
2. **PMU `PD21..24` / `PD28..29` 上電就緒位元確認**：避免長時實機追蹤出現 `dd_pmu.c:DD_PMU_PD_On() error. Power up processing time out detection.`。
3. **已與最新上游 `main`（`3b627c6`）對齊**：本分支已 rebase 至 `wynnmod/s5m2-emulator` 最新 `main`（含 PR #1、PR #4、一鍵中文啟動與 RTC 持久化、自訂容器 RTOS 負載），零衝突，並於 `node24-ffmpeg` 容器重新編譯通過全套回歸測試。
4. **P3 後續方向**：
   - 追蹤 `P1000002.MP4` / `P1000004.MOV`（HEVC 10-bit）在進入硬體前跳 OSD `0x69`（`1s --------`）的韌體上層檢核條件；
   - 推進多影格連續動態播放與音訊時脈同步；
   - 依第 4.3 節靜態地圖補齊 `CODEC_TIGA`（`0x17140000..0x17150200`、SPI 343..347）。
