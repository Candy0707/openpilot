# GPS-INS 3D 慣性導航融合模組說明文件

本模組（`gps_ins_fuser.py`）與離線驗證工具（`test_gps_ins_fuser.py`）專為 comma 裝置（openpilot / sunnypilot / CandyPilot）設計，目標是在 **20Hz** 下融合 GNSS、慣性姿態、四輪輪速與視覺里程計，提供平滑的 3D 定位、GPS 斷訊期間的穩定續航，以及區分「並行路」與「高架／平面」所需的爬升高度與坡度指標。

## 系統架構與感測器配置

模組在局部切平面座標系（**WGS84 ↔ ECEF ↔ ENU**）中運作，核心為 **9 維 Error-State Kalman Filter（ESKF）**，並採用 Joseph-form 協方差更新以確保長時間運行的數值穩定性。

| 感測器來源（Cereal） | 更新頻率／角色 | 在本模組中的用途 |
| ----- | ----- | ----- |
| `gpsLocation` / `gpsLocationExternal` | 1～10Hz 絕對錨點 | 提供經緯度、海拔、速度與航向；支援線上延遲學習（`liveLatency`）、Ring Buffer 回溯重播、依`horizontalAccuracy` 動態調整權重，以及 $3\sigma$ Mahalanobis 離群值剔除 |
| `deviceMotion` + `extrinsicsCalibration` | 20Hz 主迴圈驅動 | 提供 `locationd` 經 100Hz 預積分與初步去偏後的 3D 角速度與重力對齊 Pitch，透過外參轉為車體座標系 |
| `carState` | 車輛動態與輪速 | 四輪 `wheelSpeeds`（抗打滑中位數或非驅動輪平均）與 `vEgo` 驅動位置積分；`standstill` 觸發 ZUPT/ZARU 零偏收斂；`gearShifter` 處理倒車方向；`steeringAngleDeg` 搭配單軌模型做低速驗證 |
| `vehicleParameters` / `carParams` | 車輛幾何參數 | 提供線上學習的 `steerRatio`、`angleOffsetDeg` 與 `wheelbase`，支援 1～10 m/s 低速單軌偏航率交叉驗證 |
| `cameraOdometry`（`modelV2`） | 視覺輔助 | 提供 3D 垂直速度與俯仰角速度，在 GPS 高度雜訊大或斷訊時精準捕捉高架上匝道爬升量 |
| `magnetometer` | **不採用** | 車內金屬車體與馬達磁場干擾嚴重，刻意排除以避免航向角失準 |

## 核心演算法與狀態設計

### 1. 9 維 ESKF 狀態向量

`x = [E, N, U, yaw, pitch, bg_z, bg_y, v_scale, v_offset]`

* **ENU 位置（`E, N, U`）**：以精確 WGS84 橢球體轉換建立局部切平面，透過補償後輪速與 **NHC（非完整約束，假設車體側向與垂直速度趨近 0）** 推進位置，避免純加速度計二次積分發散。

* **姿態與殘餘零偏（`yaw, pitch, bg_z, bg_y`）**：在 `standstill == True`（停等紅燈）時自動啟用 **ZUPT / ZARU**，鎖定位置不動並快速收斂陀螺儀殘餘零偏。

* **輪速補償（`v_scale, v_offset`）**：即時估計真實車速 $v_{\text{true}} = s_v \cdot v_{\text{wheel}} + b_v$。

### 2. `liveOffset` 與 `liveLatency` 互斥線上學習

為了避免輪速比例誤差與 GPS 延遲在估計時互相耦合，兩者採用**完全互斥的觸發區間**：

| 線上學習項目 | 觸發條件 | 學習原理 | 持久化位置 |
| ----- | ----- | ----- | ----- |
| **輪速 `liveOffset`**（$s_v, b_v$） | 開闊高精度 GPS、`v_wheel ≥ 10 m/s`、**直線穩速**（`|yaw_rate| ≤ 0.05`、`|a_ego| ≤ 0.5`）、非靜止、非倒車 | 比對 GPS 多普勒車速與補償輪速，緩慢收斂並鉗制於安全範圍（$s_v \in [0.90, 1.10]$） | `Params` 鍵名 `GpsInsLiveParams` |
| **延遲 `liveLatency`**（$\tau$） | 開闊 GPS、非靜止、非倒車，且處於**加減速**（`|a_ego| ≥ 0.6`）或**轉彎**（`|yaw_rate| ≥ 0.08`） | 透過 Ring Buffer 進行次 50ms 線性插值，分別以速度波形對齊與航向波形對齊計算延遲殘差，不受 GPS 絕對位置偏差影響；各 GPS 來源獨立學習 | 同上（依 `gpsLocation` / `gpsLocationExternal` 分開儲存） |

### 3. 高架／平面與並行路輔助輸出

除了標準經緯度與不確定度，模組會同步輸出以下欄位供下游地圖匹配（HMM）使用：

* `deltaAlt15s`：過去 15 秒內的相對海拔變化量（上高架匝道通常會出現連續 `+5m` 至 `+12m` 爬升）。

* `roadGradePct`：估計道路坡度百分比（`tan(pitch) * 100`）。

* `gpsDropoutSec`：距離上次有效 GPS 的秒數，可作為高架橋下遮蔽或隧道環境特徵。

## 測試與離線 rlog / Route 回放指南

建議將 `gps_ins_fuser.py` 放在 `openpilot/sunnypilot/selfdrive/locationd/`，`test_gps_ins_fuser.py` 放在同層或 `tests/` 下。

### 1. 執行內建 7 項單元測試（不需 rlog）

```
python openpilot/sunnypilot/selfdrive/locationd/tests/test_gps_ins_fuser.py
```

驗證涵蓋：WGS84/ENU 來回精度、輪速 `liveOffset` 收斂與持久化、30 秒彎道斷訊續航、高架匝道爬升偵測、停紅燈 ZUPT 與倒車保護、未知接收器 `liveLatency` 自動學習，以及 route 資料夾數字排序。

### 2. 離線回放整個 Route 資料夾與 GPS 斷訊壓力測試

`--rlog` 可直接傳入單一 `rlog.zst` 檔案，或直接傳入整個 route 資料夾（自動依 segment 數字順序 `0, 1, 2, ..., 10` 串接，優先讀取 `rlog.zst` 並於缺失時退回 `qlog.zst`）：

```
python openpilot/sunnypilot/selfdrive/locationd/tests/test_gps_ins_fuser.py \
  --rlog /data/replay/00000046--fc30aeab19 \
  --dropout 60:90 \
  --dropout 600:630 \
  --dropout 1200:1230 \
  --params-json params/live_params.json \
  --export-html params/live_map.html \
  --export-geojson params/track.geojson
```

常用參數說明：

| 參數 | 說明 |
| ----- | ----- |
| `--rlog PATH` | 單一 `rlog.zst`／`qlog.zst` 檔案路徑，或整個 route 資料夾路徑 |
| `--segments START:END` | 只回放指定 segment 範圍（含頭尾，例如 `0:5` 只跑前 6 分鐘），適合快速驗證長途 route |
| `--dropout START:END` | 人為遮蔽指定秒數區間的 GPS（相對於回放起點，可重複指定多段），並拿被遮蔽的真實 GPS 計算斷訊期間 RMSE、P95 與最大漂移 |
| `--params-json PATH` | 以本機 JSON 模擬 openpilot `Params`，保存並延續 `liveOffset` 與 `liveLatency` |
| `--export-html PATH` | 匯出獨立 Leaflet 互動式地圖，疊加顯示融合軌跡（藍線）、原始 GPS（灰線）、斷訊對照真值（紅虛線）與高架爬升點（黃點） |
| `--export-geojson PATH` | 匯出 3D GeoJSON 軌跡檔，可匯入 QGIS 或 geojson.io 進階分析 |

## 實測調校與常見排錯

* **高架爬升符號相反**：不同 openpilot 分支對 `cameraOdometry.trans[2]` 的上下方向定義可能相反。若實測上高架匝道時 `delta_alt_15s` 呈現負值，將 `v_up=-float(trans[2])` 調整為 `float(trans[2])` 即可。

* **二次發車熱啟動測試**：先用一段開闊路段跑一次產生 `live_params.json`，再以同一個 `--params-json` 執行斷訊路段回放，即可重現已收斂後的實際車機表現。

* **定位精度上限提醒**：本模組在原生 GNSS 下能將斷訊續航、軌跡平滑度與高架／並行路區分能力大幅提升；若需要 1～2 公分級全球絕對座標，可將外接雙頻 RTK 接收器接入 `gpsLocationExternal`，本濾波器會依 `horizontalAccuracy` 自動提高 RTK 權重無縫銜接。# GPS-INS 3D 慣性導航融合模組說明文件

本模組（`gps_ins_fuser.py`）與離線驗證工具（`test_gps_ins_fuser.py`）專為 comma 裝置（openpilot / sunnypilot / CandyPilot）設計，目標是在 **20Hz** 下融合 GNSS、慣性姿態、四輪輪速與視覺里程計，提供平滑的 3D 定位、GPS 斷訊期間的穩定續航，以及區分「並行路」與「高架／平面」所需的爬升高度與坡度指標。