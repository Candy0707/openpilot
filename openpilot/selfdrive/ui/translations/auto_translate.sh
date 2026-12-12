#!/usr/bin/env bash
set -euo pipefail

# 取得目前腳本所在目錄（translations）與專案根目錄（供 codex --cd 使用）
DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd)"
ROOT="$DIR/../../../../"
LANGUAGES_FILE="$DIR/languages.json"

# 切換至 translations 目錄並先執行 update_translations.py 更新 app.pot 與所有 app_*.po
cd "$DIR"
python update_translations.py

# 檢查系統是否已安裝 codex CLI，未安裝則提示安裝網址並中止
command -v codex >/dev/null || {
  echo "Install codex CLI to continue:"
  echo "-> https://developers.openai.com/codex/cli"
  echo
  exit 1
}

# 確認 languages.json 存在，避免後續解析語系清單時失敗
if [[ ! -f "$LANGUAGES_FILE" ]]; then
  echo "Error: languages.json not found at $LANGUAGES_FILE" >&2
  exit 1
fi

# 透過 python3 解析 languages.json（與 update_translations.py 讀取來源一致，不需額外安裝 jq）；
# 先將語系顯示名稱與代碼讀入陣列，避免迴圈內呼叫 codex 時干擾標準輸入
LANG_LABELS=()
LANG_CODES=()
while IFS=$'\t' read -r lang_label lang_code; do
  [[ -z "$lang_code" ]] && continue
  LANG_LABELS+=("$lang_label")
  LANG_CODES+=("$lang_code")
done < <(python3 -c '
import json, sys

with open(sys.argv[1], encoding="utf-8") as f:
  languages = json.load(f)

for label, code in languages.items():
  print(f"{label}\t{code}")
' "$LANGUAGES_FILE")

TOTAL="${#LANG_CODES[@]}"
if [[ "$TOTAL" -eq 0 ]]; then
  echo "Error: No languages found in $LANGUAGES_FILE" >&2
  exit 1
fi

# 循序逐一處理 languages.json 中的所有語系（包含 app_en.po）
for ((i = 0; i < TOTAL; i++)); do
  lang_label="${LANG_LABELS[$i]}"
  lang_code="${LANG_CODES[$i]}"
  po_file="$DIR/app_${lang_code}.po"
  po_rel_path="openpilot/selfdrive/ui/translations/app_${lang_code}.po"

  # 確認目標 .po 檔案存在（正常情況已由 update_translations.py 建立或合併完成）
  if [[ ! -f "$po_file" ]]; then
    echo "Error: Expected translation file not found: $po_file" >&2
    exit 1
  fi

  echo "============================================================"
  echo "[$((i + 1))/$TOTAL] Translating ${lang_label} (${lang_code}) -> ${po_rel_path}"
  echo "============================================================"

  # 保留原始 codex 執行參數與翻譯條件，並限定每次執行僅原地更新當前目標語系的 .po 檔
  codex exec --cd "$ROOT" -c 'model_reasoning_effort="low"' --dangerously-bypass-approvals-and-sandbox "$(cat <<EOF
Update openpilot UI translations in ${po_rel_path} for language ${lang_label} (${lang_code}).
- Only modify ${po_rel_path}; do not edit other .po files in this run.
- Translate English UI text naturally.
- Preserve placeholders (%n, %1, {}, {:.1f}), HTML/tags, and plural forms.
- Edit .po files in place.
- Print a short summary of changes.
- All strings should be translated. Don't stop until it's 100%.
- Be mindful of the layout/style of the UI and length of the original English string.
EOF
)"
done

echo "All ${TOTAL} languages translated successfully."