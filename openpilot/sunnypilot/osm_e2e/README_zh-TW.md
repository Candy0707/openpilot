# 動態E2E（OSM 號誌判定）— comma 端版本（2026-12-15）

原本的動態E2E 判定全部在 opview 手機上跑（`lib/services/osm/osm_exp_service.dart`），comma 只照手機送來的指令做。
這一版把判定搬到 comma 上：

- **定位**：用 comma 自己的 GPS，加上 `gps_ins_fuser`（GPS＋陀螺儀＋輪速＋相機里程計的 9 維 ESKF）融合
- **資料**：OSM 號誌與道路資料，和 opview 用的是同一份（opview-osm Release 的 `tw_roads.bin.gz`）
- **判斷**：道路比對、沿路找號誌、依車速決定要不要切 E2E。演算法和常數都跟手機版一樣
- **高架 / 平面**：用 EKF 的相對高度判斷在哪一層。這是 comma 端新增的，手機版沒有
- **不做**號誌偵測（不用相機）

opview 手機版仍然可以同時使用。手機或 comma 任一方要求 E2E，就切到 E2E。

---

## 1. 架構

```
GitHub opview-osm（每月由 Geofabrik taiwan-latest 重新產生）
  └ Release：tw_signals.json（更新資訊）、tw_roads.bin.gz（道路＋號誌，約 25 MB）
        │ mapd_manager → OsmE2eUpdater（sunnypilot/osm_e2e/data.py）
        │   手動：設定「檢查」/ sunnylink「立即檢查更新」→ OsmE2eUpdateNow
        │   自動：OsmE2eAutoUpdate 開啟時，每次點火檢查一次（點火後 100 秒，沒網路每 2 分鐘重試，最多 3 次）
        ▼
<mapd 根目錄>/e2e/tw_roads.bin（已解壓，約 53 MB）＋ tw_roads.json（本機資訊）

gpsLocation / gpsLocationExternal ─┐
deviceMotion（陀螺儀、姿態）────────┤
carState（輪速、vEgo、檔位）────────┼→ gps_ins_fuser（20 Hz ESKF）→ gpsLocationIns（位置、航向、高度、標準差）
cameraOdometry（相機里程計）────────┤                                   │
extrinsicsCalibration（外參）──────┘                                   ▼
                                       osm_e2ed（10 Hz）：道路比對 → 高度選層 → 往前找號誌 → Decider
                                                                       │ osmE2E（mode = blended / none）
opview 手機 → opviewd → opviewIntersection ─────────────────────────────┤
                                                                       ▼
                                       plannerd / longitudinal_planner：任一方 blended → 不混合，直接用模型 E2E 加速度
```

## 2. 檔案

| 檔案 | 新增 / 修改 | 內容 |
|---|---|---|
| `openpilot/sunnypilot/osm_e2e/roads.py` | 新增 | 讀 `tw_roads.bin`（numpy memmap）、道路比對、往前找號誌 |
| `openpilot/sunnypilot/osm_e2e/decider.py` | 新增 | Decider、TargetTracker、車速上限、LayerResolver（高度選層） |
| `openpilot/sunnypilot/osm_e2e/osm_e2ed.py` | 新增 | 常駐程式（行駛中且開啟時執行），發出 `osmE2E` |
| `openpilot/sunnypilot/osm_e2e/data.py` | 新增 | 下載、SHA-256 驗證、解壓、格式驗證、自動更新、狀態參數 |
| `openpilot/sunnypilot/osm_e2e/planner.py` | 新增 | plannerd 讀 `osmE2E`、和手機指令合併 |
| `openpilot/sunnypilot/osm_e2e/tests/test_osm_e2e.py` | 新增 | 單元測試（程式產生的小地圖，不需要網路） |
| `openpilot/sunnypilot/selfdrive/locationd/gps_ins_fuser.py` | 修改 | 修三個問題，見第 6 節 |
| `openpilot/cereal/custom.capnp` | 修改 | `CustomReserved13` 改成 `OsmE2E`（ID 不變） |
| `openpilot/cereal/log.capnp` | 修改 | `customReserved13 @139` 改成 `osmE2E @139` |
| `openpilot/cereal/services.py` | 修改 | 新增 `osmE2E`（10 Hz） |
| `openpilot/common/params_keys.h` | 修改 | 新增 9 個參數，見第 3 節 |
| `openpilot/system/manager/process_config.py` | 修改 | 新增 `osm_e2ed`（行駛中且 `OsmE2eEnabled`） |
| `openpilot/selfdrive/controls/plannerd.py` | 修改 | 訂閱 `osmE2E`，並加入 ignore 清單（沒開時不影響 valid） |
| `openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py` | 修改 | 手機指令和 comma 指令取「任一方要 E2E」 |
| `openpilot/sunnypilot/mapd/mapd_manager.py` | 修改 | 每秒呼叫資料更新；「刪除圖資」時一起刪除號誌資料 |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/osm.py` | 修改 | tici / tizi：設定 → OSM 頁新增 4 個項目 |
| `openpilot/selfdrive/ui/sunnypilot/mici/layouts/osm_e2e.py` | 新增 | mici（comma 4）：動態E2E 設定頁 |
| `openpilot/selfdrive/ui/sunnypilot/mici/layouts/settings.py` | 修改 | mici 設定列新增「動態E2E」按鈕 |
| `openpilot/selfdrive/ui/translations/app_zh-CHT.po` | 修改 | 新增 44 條繁體中文翻譯 |
| `openpilot/sunnypilot/sunnylink/settings_ui.json` | 修改 | 巡航頁新增「動態E2E（OSM 號誌判定）」區塊（只插入，其他內容不動） |
| `openpilot/sunnypilot/sunnylink/settings_ui_src/pages/cruise.yaml` | 修改 | 同上的原始 YAML |

## 3. 參數

| 參數 | 型別 / 預設 | 說明 |
|---|---|---|
| `OsmE2eEnabled` | BOOL / 0 | 主開關（備份） |
| `OsmE2eEnterProfile` | INT / 1 | 切換距離：0 短、1 中、2 長（備份） |
| `OsmE2eAutoUpdate` | BOOL / 1 | 點火時自動檢查號誌資料（備份） |
| `OsmE2eRepo` | STRING / `herizon1054/opview-osm` | 更新來源（和 opview 相同；UI 沒開放修改，需要時用 SSH 改） |
| `OsmE2eUpdateNow` | BOOL（開機清除） | 設成 1 = 立即檢查，mapd_manager 開始檢查後自動清回 0 |
| `OsmE2eStatus` | JSON | `{state: idle/checking/downloading/error, code, progress, t}` |
| `OsmE2eDataInfo` | JSON | 本機資料：`osm_time`、`built_time`、`sha256`、`ways`、`centers`、`signals`、`downloaded` |
| `OsmE2eLastCheck` | STRING | 最後一次檢查（epoch 秒） |
| `OsmE2eDataDesc` | STRING | 給 sunnylink「號誌資料」欄位顯示的一行繁中，例如 `OSM 2026-12-14・最後檢查 2026-12-15 17:10・已是最新版` |

## 4. 資料下載與更新（data.py）

1. 讀 `https://github.com/<repo>/releases/latest/download/tw_signals.json`，檢查 `roads.format == 1`、`file`、`size`、`sha256`
2. 本機 `osm_time` 不比遠端舊，而且 SHA 相同 → 「已是最新版」，不下載（只抓約 1 KB 的 tw_signals.json）
3. 先確認儲存空間：要有 gz 大小 + 解壓大小 × 1.2 + 50 MB
4. 串流下載 `tw_roads.bin.gz`，邊下載邊算 SHA-256，並更新進度（0～90%）
5. 大小或 SHA 不符 → 刪除暫存檔，保留舊資料
6. 串流解壓成 `tw_roads.bin.download`，再用 `RoadsDB` 開一次驗證格式（道路數 < 1000 視為錯誤）
7. `os.replace` 換上新檔，寫入 `tw_roads.json`。osm_e2ed 每 5 秒檢查一次檔案的 mtime 和大小，有變就重新載入，不需要重開機
8. **什麼時候檢查**（2026-12-15 下午改）：
   - **點火**：offroad → onroad 時（開機時已經在 onroad 也算一次）。等 100 秒讓網路或熱點連上，再檢查一次；同一次點火期間不會重複檢查
   - **沒網路或連線失敗**：每 2 分鐘重試，同一次點火最多 3 次；熄火時還沒檢查就取消，等下次點火
   - **手動**：設定的「檢查」按鈕、sunnylink 的「立即檢查更新」，隨時可用
   - **檢查結果**：`OsmE2eStatus.code` 會是 `up_to_date`（已是最新版）、`updated`（已更新為最新版）或錯誤原因。設定頁、mici、sunnylink 都會顯示，一直保留到下次檢查

實測（本機，2026-12-15）：第一次下載＋驗證約 2 秒；第二次檢查回「已是最新版」；點火延遲、同一次點火不重複、熄火取消、沒網路最多重試 3 次、自動更新關閉時不檢查，都用模擬的點火流程測過；來源格式錯誤 → `bad_repo`；來源不存在 → `no_release`；刪除後 Desc 顯示「尚未下載號誌資料」。

## 5. 判斷規則

### 和手機版相同（常數一樣）

- **比對**：35 m 內、航向差 50° 內的線段。分數 = 距離 / 10 + 航向差 / 25，再加上車速、連續性等加減分
- **往前找**：最多 300 m、最多接 4 條路。接路時同名且轉角 < 60° 的路優先，否則選轉角最小且 < 45° 的路
- **進入距離**：依車速在 40 → 90 km/h 之間插值
  - 短：30 → 150 m
  - 中：40 → 160 m（預設）
  - 長：50 → 170 m
- **維持與解除**：進入後維持到通過 10 m；進入和解除都要連續 0.5 秒
- **換目標**：舊目標在 25 m 內時保留到通過
- **車速上限**：一般 80 km/h；省道上的號誌、行人穿越號誌、平交道為 90 km/h
- **目標種類**：只有路口號誌、行人穿越號誌、鐵路平交道

### 刻意不同

| 項目 | 手機版 | comma 端 | 原因 |
|---|---|---|---|
| 沒標號誌的路口 | 相機看到兩次號誌才算 | 不算 | 不做號誌偵測（依你的需求） |
| 上下重疊分不出層 / 相鄰平行道路 | ≥ 70 km/h 要相機確認 | **先用高度選層**；還是分不出來時 70 km/h 以下照最近路口切，以上不切 | 你選的規則 |
| 省道判斷 | TDX 路段等級優先，沒有才用 OSM | 只用 OSM（trunk / primary 及其 link） | comma 的 `tdx` 訊息沒有道路等級 |
| 定位 | 手機 GPS（1 Hz）＋手機端 4 狀態 EKF | comma GPS＋gps_ins_fuser 9 維 ESKF（20 Hz），位置標準差 ≤ 15 m、航向標準差 ≤ 15° 才用；融合還沒收斂時退回原始 GPS（精度 ≤ 25 m），並用 `gpsLatencySec × 車速` 補延遲 | |
| 隧道推算（tunnel_dr） | 沿道路吸附推算 | 不做；靠 EKF 自己推算，標準差 > 15 m 就停 | 先求簡單，看實車紀錄再加 |
| 指令有效時間 | 1.5 秒，每 0.5 秒送一次 | 1 秒，每 0.1 秒發一次 | 同一台機器上，不需要容忍網路延遲 |

## 6. gps_ins_fuser.py 修正（原本 comma 上根本沒有在跑）

原始檔（你上傳的版本）用模擬的 cereal 環境跑過，兩個問題都會讓它一啟動就當掉，manager 會不斷重啟它：

1. `from cereal import car` 會 ModuleNotFoundError：sunnypilot 新版沒有頂層 `cereal` 套件。改成 `from opendbc.car.structs import car` 加上 `messaging.log_from_bytes`，和 plannerd 的寫法相同
2. 欄位寫在 Event 根節點（`out.gpsOK = …`），會 AttributeError（`struct has no such member; name = gpsOK`）。改成寫在 `msg.gpsLocationIns`；`valid` 改成「融合有效**或**原始 GPS 可用」

另外兩個會讓高度偏掉的問題，高架 / 平面判斷要靠高度，所以一起修：

3. `deviceMotion.orientationNED` 是**裝置**的姿態，原本直接當成車身俯仰角，多了安裝俯仰角（rpyCalib，常見 1～4°）。推算的高度每公里會偏 17～70 m。新增 `car_orientation_ned()`，用外參把它轉成車身姿態
4. `cameraOdometry.trans / rot` 也是**裝置**座標（log.capnp 的註解寫 in device frame），原本直接拿 `trans[2]` 當垂直速度。改成先乘 `calib_from_device`

修正後用模擬資料跑完整的 `main()`（401 個 tick），每筆 `gpsLocationIns` 都正常發出、`fused = True`。

## 7. 高架 / 平面判斷（LayerResolver）

每次比對不模糊時（只有一層，或靠連續性選出來的），記下「當時的高度、那條路的高度層、里程」當參考。
之後遇到分不出層的重疊路段時，算 dz = 現在高度 − 參考高度：

| dz | 判斷 |
|---|---|
| ≥ +4 m | 選比參考層高的候選 |
| ≤ −4 m | 選比參考層低的候選 |
| \|dz\| ≤ 2.5 m | 選同一層 |
| 其他 | 分不出來 |

- 只剩**一條**路符合條件才算選到
- 參考超過 3 km 或 5 分鐘，或 EKF 高度標準差 > 6 m → 不判斷
- 高度層的定義：OSM 有標 layer 就用 layer；沒標時橋 = 1、隧道 = −1、平面 = 0

用真實台灣資料找出 300 個分不出層的點，給定「1 km 前確定在平面、每層高 7 m ± 1 m」的高度，結果：選對 516 次、選錯 0 次、分不出來 176 次（多半是兩條候選都比參考層高）。
**這是用理想高度做的模擬**，實車上 EKF 高度的漂移要看紀錄確認，門檻可能需要再調。

## 8. UI

- **tici / tizi**（設定 → OSM，接在原本的國家 / 州下面）：
  - 「動態E2E（OSM 號誌判定）」開關
  - 「路口號誌 E2E 切換距離」：短 / 中 / 長，開關打開才顯示
  - 「號誌資料」：右邊顯示 `OSM 日期 | 上次檢查：x 前 | 已是最新版`（或「已更新為最新版」、錯誤原因），按「檢查」立即更新，下載中顯示百分比
  - 「自動更新號誌資料」開關：開啟時每次點火檢查
  - 「已下載的圖資」大小包含號誌資料；按刪除會一起刪掉
- **mici（comma 4）**：設定列多一個「動態E2E」按鈕（在 sunnylink 後面），裡面有開關、切換距離（點一下循環短 / 中 / 長）、號誌資料（點一下立即檢查；副標題顯示 `OSM 日期 | 已是最新版`，或下載進度）、自動更新（點火時檢查）
  - 圖示暫時借用方向盤圖示（`icons_mici/wheel.png`）：repo 的圖示是 Git LFS，這次沒有新增圖檔
- **sunnylink**：巡航（Cruise）頁新增「動態E2E（OSM 號誌判定）」區塊，包含開關、切換距離、號誌資料資訊、「立即檢查更新號誌資料」（打開後裝置開始檢查就自動關掉）、自動更新

**注意**：UI 文字用英文 msgid 加上 `app_zh-CHT.po` 翻譯。原因是字型只會載入翻譯檔裡出現的字元，直接在程式裡寫中文可能顯示成方框。動態文字的分隔符號也改用 ASCII 的 `|`。

## 9. 安裝

1. 把 zip 解壓到 repo 根目錄（和 `openpilot/`、`launch_openpilot.sh` 同一層），覆蓋原本的檔案
2. 因為改了 `params_keys.h` 和 `cereal/*.capnp`，**要重新編譯**（`scons -j$(nproc)`，或照你平常的建置流程）
3. 重開機
4. 到設定 → OSM，按「號誌資料」的「檢查」（約 25 MB；需要網路），再打開「動態E2E（OSM 號誌判定）」

## 10. 實車要看什麼（rlog / qlog 的 `osmE2E`）

| 欄位 | 看什麼 |
|---|---|
| `posSrc` | 大部分時間應該是 `fused`；長時間 `gps` 代表融合沒有收斂；`none` 代表沒有定位 |
| `known`、`why` | `no_road`：比對不到道路；`gps`：定位逾時；`stacked_fast`：分不出層且 ≥ 70 km/h，所以不切 |
| `distance`、`enterDistance`、`mode` | 切換時 `distance` 約等於 `enterDistance` 減掉 0.5 秒的行駛距離 |
| `stacked`、`layerPick`、`relAlt` | 經過高架路段時，`layerPick` 選的層要對；`relAlt` 在高架上應該約 +6～15 m |
| `gpsLocationIns.wheelSpeedScale` / `gpsLatencySec` | 學到的輪速比例（約 0.97～1.03）與 GPS 延遲 |

## 11. 已知限制

- **你自己那台 comma 的 GPS 壞了、4G 模組也拆了**：沒有 `gpsLocation`，所以 gps_ins_fuser 不會初始化，osm_e2ed 的 `posSrc` 會一直是 `none`，**不會介入**。依你的決定，這一版不接手機 GPS。在你那台上，動態E2E 還是只靠 opview 手機
- **相鄰平行道路**（側車道、平行道路；同一層、30 m 內、方向差 < 30°）沿用手機版規則：≥ 70 km/h 不切。手機版這裡是相機確認，comma 端沒有相機，所以這些地方 70 km/h 以上會漏切
- 高度選層的門檻（4 m / 2.5 m）是依常見高架高度訂的，還沒有實車紀錄驗證
- `settings_ui_src/pages/cruise.yaml` 和現有的 `settings_ui.json` 原本就不同步：json 有些項目 yaml 裡沒有。所以這次是直接把新區塊插進 json，**不要**重跑 `compile_settings_ui.py`，否則會把那些項目洗掉
- 資料只有台灣（opview-osm 只產生台灣）

## 12. 測試

- `pytest openpilot/sunnypilot/osm_e2e/tests/test_osm_e2e.py`：9 項全部通過，涵蓋載入、比對、往前找、連續性、高度選層、進入距離、Decider、hold、plannerd 指令有效時間與合併
- 和 opview 的 `roads_ref.py` 對照（真實台灣資料，2483 個比對點）：比對結果 2483 / 2483 相同，往前找 4966 / 4966 相同
- 效能（x86）：比對平均 0.11 ms，最慢 0.4 ms；往前找 2 次 0.06 ms；載入 0.06 秒；RSS 約 157 MB（含 memmap）
- 模擬在 150 條真實道路上，沿路接近號誌（30～60 km/h，GPS 雜訊 1.5 m）：切換時的距離 − 進入距離，中位數 −7.5 m（p10 −15.9、p90 −3.7），符合 0.5 秒確認時間；解除在通過約 14～18 m 時（10 m 加上 0.5 秒）
- `osmE2E` / `gpsLocationIns` 用 pycapnp 實際編譯 schema 並填值確認過
