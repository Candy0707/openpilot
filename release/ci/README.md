# CandyPilot CI/CD 自動化架構說明

> License: MIT — Copyright (c) 2026 Candy

本文件說明 CandyPilot 的分支拓撲、GitHub Actions 工作流設定、必要權限與單元測試方式。

## 1. 分支與 Prebuilt 對應關係

| 開發／整合分支 | 來源與整合方式 | 觸發時機 | 對應 Prebuilt 分支 | 推送 Git Tag |
|---|---|---|---|---|
| `master` | 由 `master-dev` 手動發布（保留歷史 `--no-ff`、更新 `version.h` 與 AI `CHANGELOG.md`） | 手動執行 `candypilot-release.yaml` | `releases` | 是（`release/yyyy.mm.dd.hh.mm`） |
| `master-dev` | 重設回 `master` ＋ 掃描所有 `master-dev-*` 分支並 squash 通過驗證者（保留 `master-dev-*`） | `master-dev-*` 完成 `tests.yaml` 後自動觸發／手動 | `dev` | 否 |
| `master-sunnypilot` | 模式 A：`sunnypilot/master` 為底 ＋ 3-way merge 疊加自家 `master` | 每週一台灣時間 00:00、`master` push、手動 | `sunnypilot` | 否 |
| `master-sunnypilot-dev` | 模式 A：`sunnypilot/master-dev` 為底 ＋ 3-way merge 疊加自家 `master-dev` | 每週一台灣時間 00:00、`master-dev` push、手動 | `sunnypilot-dev` | 否 |

## 2. 啟用前必做設定（GitHub Repository Secrets）

請在 GitHub 倉庫的 **Settings → Secrets and variables → Actions → New repository secret** 新增一組 Fine-grained Personal Access Token：

- Secret 名稱：`CI_PAT`
- 必要權限（僅授權給此 CandyPilot 倉庫即可；`Metadata: Read-only` 會由系統自動勾選）：
  - **Contents**：Read and write（推送 `master-dev`、`master-sunnypilot*`、Prebuilt 分支與 Tag）
  - **Pull requests**：Read and write（自動建立／更新／關閉上游衝突 PR）
  - **Actions**：Read and write（派發與查詢 workflow 狀態）
  - **Workflows**：Read and write（還原 `.github/workflows/` 時避免 GitHub 拒絕推送）

> 補充說明：
> - 查詢 Check Runs 狀態（檢查 `master-dev-*` 與建置前測試是否通過）直接使用內建 `GITHUB_TOKEN`（工作流已宣告 `checks: read`），因 Fine-grained PAT 本身不提供 `Checks` 權限選項。
> - GitHub Models（撰寫繁體中文 `CHANGELOG.md`）同樣直接使用內建 `GITHUB_TOKEN`（工作流已宣告 `models: read`），無需額外申請 API Key。

## 3. 驗證通過標準

`tests.yaml` 會在所有開發分支（排除 `releases`、`dev`、`sunnypilot`、`sunnypilot-dev`）push 時自動執行。
`release/ci/check_ci_status.py` 認定通過驗證的必過項目為：

1. `static analysis`（語法與 lint 無報錯）
2. `build release`（編譯與基本啟動檢查無錯誤）
3. `unit tests`（單元測試通過、無 crash）

## 4. 上游整合與 Conflict PR 處理流程

1. `candypilot-upstream-sync.yaml` 每次整合都會在 commit trailer 記錄 `Upstream-SHA` 與 `Overlay-SHA`。
2. 發生衝突時，腳本會建立 `conflict/<target_branch>` 並開啟帶有 `upstream-conflict` 標籤的 PR 指向目標分支，列出衝突檔案清單。
3. 手動解決並合併 PR 後，在**上游或自家有新 commit 之前**，排程不會覆蓋你的手動解法。
4. 建議在倉庫內停用或移除原版 `.github/workflows/sunnypilot-build-prebuilt.yaml` 與 `.github/workflows/sunnypilot-master-dev-prep.yaml`，避免重複觸發。

## 5. 執行單元測試

所有 CI 模組的單元測試皆位於 `release/tests/`：

```bash
python3 -m unittest discover -s release/tests -v
```
