# 參與開發

從最新的 `main` 建立工作分支。用 [Conventional Commits](https://www.conventionalcommits.org/) 寫清楚變更範圍，例如 `docs: clarify Ward V7 startup`。提交前閱讀[開發規範](DEVELOPMENT_STANDARDS.md)。

## 依改動選擇檢查

| 改動 | 檢查 | 證據界線 |
| --- | --- | --- |
| 首頁、操作文件、雙機設定 | `python3 tools/check_ward.py` | 只檢查本機連結、程式語法、發布清單及兩端設定 |
| 取得兩個 V7 安裝包 | `python3 tools/check_ward.py --downloads ~/Downloads` | 核對檔名、大小和 SHA-256 |
| 原始資產與封存資料 | `git lfs pull` 後執行 `python3 tools/verify_repository.py` | 需要完整 LFS 內容，保留失敗訊息 |
| 輪胎、感測器、控制或導航 | 依[實驗指南](docs/ward-v7/REPRODUCIBILITY.md)保留每次輸入、輸出與失敗紀錄 | 列出模擬或實機環境及未驗證項目 |

送出 Pull Request 後由審查者確認變更再合併。工作流程只做輕量檢查，不會連線到 T35、執行 Isaac Sim 或發送車體命令。

配對金鑰、帳密與私人網路資訊留在部署環境。對外分享前檢查日誌、螢幕截圖與影片。若更換發布資產，建立新版本並保留歷史雜湊及原始證據。

## 歷史資料保護

CI 以 PR 基準提交核對既有 archive、evidence、assets、V66 2.0 與 2.4 快照及匯入與發布清單，並保護匯入清單列出的工具和報告。新版本另建目錄，新增實驗以新批次保存。外部下載包仍須另行驗證。
