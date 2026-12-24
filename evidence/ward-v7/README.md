# 病房 V7 實驗資料索引

本目錄補存 Isaac Sim 病房、CustomRobot v3 和 T35 的實驗資料。早期 V66 建圖、輪地接觸與車體稽核在原本的 [evidence](../) 路徑，共 158 份既有檔案，已用檔案內容或 Git LFS SHA-256 與本機來源比對。

| 資料夾 | 內容 |
| --- | --- |
| [rollover](rollover/) | 2026-12-09 三次 60 Hz 翻覆診斷。逐步資料含輪速與目標、碰撞衝量、底盤姿態及第三次的上半身運動。三份 JSONL 與本機原檔逐位元組相同。 |
| [t35-runs](t35-runs/) | T35 上 50 次測試工作階段的 451 份日誌、設定與地圖產物，依 11 月與 12 月分成兩個壓縮包。以 `run-index.csv` 查執行編號。 |
| [isaac-kit](isaac-kit/) | 九份 Isaac Sim Kit 日誌的實驗相關摘錄，保留原行號與時間。內附 12 月 8 日翻覆的 T35／Kit／影片時間對照。 |
| [vehicle-audits](vehicle-audits/) | 三份 CustomRobot v3 場景、輪組與質量離線稽核，以及兩組舊底盤／控制 USD 的比對資料。 |
| [legacy-mapping](legacy-mapping/) | 早期候選地圖、SLAM 姿態圖，以及兩次實驗共用的 V66 參數快照。 |

既有早期紀錄包含六個 `mapping_session_*`（建圖、感測時間、控制追蹤）、四個 `wheel_contact_*`（接觸配對、輪速和 collider）、兩個 `vehicle_audit_*`（車體參數與執行樣本）、輔助輪轉向過渡和 V66 離線比較。同一檔案保留一份。程式版本見 [導航來源](../../navigation/) 與 [歷史專案](../../archive/)。

整段桌面錄影、暫存截圖、完整 Kit 主機日誌及 RViz 產生的 shader／字型副本保留在原環境。GitHub 的可回看影片見 [Ward V7 發布頁](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/tag/ward-v7-2026.12.10)。此處以 JSONL、日誌與地圖重查數據。各檔案可使用 [SHA256SUMS.txt](SHA256SUMS.txt) 核對。
