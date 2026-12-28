#!/usr/bin/env bash
# MIT License
#
# Copyright (c) 2026 Candy
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#
# CandyPilot Prebuilt 發布腳本：將編譯好的輸出目錄打包並強制推送至目標 prebuilt 分支。

set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"
cd "$DIR"

# 接收命令列參數
SOURCE_DIR=$1
OUTPUT_DIR=$2
DEV_BRANCH=$3
VERSION=$4
GIT_ORIGIN=$5
EXTRA_VERSION_IDENTIFIER=$6

# 參數基本檢查
if [ -z "$SOURCE_DIR" ] || [ -z "$OUTPUT_DIR" ]; then
    echo "Error: No source or output directory provided."
    exit 1
fi

if [ -z "$DEV_BRANCH" ] || [ -z "$VERSION" ]; then
    echo "Error: No target branch or version provided."
    exit 1
fi

if [ -z "$GIT_ORIGIN" ]; then
    echo "Error: No GIT_ORIGIN provided."
    exit 1
fi

# 寫入版本標頭檔（維持 SUNNYPILOT_VERSION 巨集名稱以相容 openpilot 核心）
echo "#define SUNNYPILOT_VERSION \"$VERSION\"" > "${OUTPUT_DIR}/openpilot/sunnypilot/common/version.h"

echo "[-] Setting up repo T=$SECONDS"
cd "$OUTPUT_DIR"
git init

git rm -rf "$OUTPUT_DIR/.git" || true
git remote remove origin || true
git remote add origin "$GIT_ORIGIN"

# 若輸出目錄包含 LFS 設定，安裝 LFS hook
if [ -f lfs.py ] && grep -qs 'filter=lfs' .gitattributes; then
  ./lfs.py install
fi

# 嘗試拉取既有目標分支；若尚不存在則建立初始提交並推送
git fetch --depth 1 origin "$DEV_BRANCH" || (
  git checkout -b "$DEV_BRANCH" &&
  git commit --allow-empty -m "candypilot v$VERSION release" &&
  git push -u origin "$DEV_BRANCH"
)

echo "[-] committing version $VERSION T=$SECONDS"
git add -f .

# 確認輸出樹中不含 git submodule link（避免裝置端啟動失敗）
if git ls-files -s | awk '$1 == "160000" { found = 1; print } END { exit !found }'; then
    echo "Error: submodules found in release tree."
    exit 1
fi

# 收集來源 commit hash、台灣時間戳與來源版本號
GIT_HASH=$(git --git-dir="$SOURCE_DIR/.git" rev-parse HEAD)
DATETIME=$(TZ='Asia/Taipei' date '+%Y-%m-%dT%H:%M:%S%z')
SP_VERSION=$(awk -F\" '{print $2}' "$SOURCE_DIR/openpilot/sunnypilot/common/version.h")

# 建立 candypilot 格式的發布提交訊息
git commit -a -m "candypilot v$VERSION
version: candypilot v$SP_VERSION (${EXTRA_VERSION_IDENTIFIER})
date: $DATETIME
source commit: $GIT_HASH
"
git branch --set-upstream-to=origin/"$DEV_BRANCH"
git branch -m "$DEV_BRANCH"

# 強制推送至目標 prebuilt 分支
echo "[-] pushing T=$SECONDS"
git push -f origin "$DEV_BRANCH"
