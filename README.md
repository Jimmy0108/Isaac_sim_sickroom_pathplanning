<div align="center">

# Isaac Sim 病房 AMR 導航

**CustomRobot v3 在模擬病房中建圖、定位，並依指定的位置與朝向導航。**

[![Ward V7](https://img.shields.io/badge/Ward-V7-115E59)](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/tag/ward-v7-2026.12.10)
[![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-PhysX-526F16?logo=nvidia&logoColor=white)](navigation/isaac_ward/)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](navigation/t35/)
[![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)](tools/)
[![V66](https://img.shields.io/badge/V66-2.4-724A95)](navigation/t35/v66_24/)

[安裝與操作](docs/ward-v7/OPERATION.md) · [架構與參數](docs/ward-v7/ARCHITECTURE.md) · [排除故障](docs/ward-v7/TROUBLESHOOTING.md) · [重現實驗](docs/ward-v7/REPRODUCIBILITY.md) · [雙人協作](#雙人協作) · [版本紀錄](CHANGELOG.md)

<img width="32%" src="docs/ward-v7/media/nav-5.jpg" alt="第 5 秒，車輛在病房左下方"> <img width="32%" src="docs/ward-v7/media/nav-45.jpg" alt="第 45 秒，車輛移向床邊"> <img width="32%" src="docs/ward-v7/media/nav-95.jpg" alt="第 95 秒，車輛靠近病床">

[觀看病房導航示範（MP4）](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/download/ward-v7-2026.12.10/ward-navigation-demo-20261210.mp4) · Isaac Sim 模擬錄影，第 5、45、95 秒

</div>

## 第一次使用

Isaac Sim 主機負責六輪車體、光達與物理模擬。T35 執行 ROS 2 Humble，接收感測資料、建立地圖並規劃路徑。兩台主機請使用同一版發布包。

| 執行位置 | 下載 2026-12-10 發布包 | 啟動入口 |
| --- | --- | --- |
| Isaac Sim | [完整病房與車體 ZIP](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/download/ward-v7-2026.12.10/ward-v7-isaac-20261210.zip) | 開啟 `Ward_CustomRobot_v3.usd` |
| T35 | [雙導航程式 ZIP](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/download/ward-v7-2026.12.10/ward-v7-t35-20261210.zip) | 解壓後進入 `V66_T35_DualNav_Ward/` |

1. **配對**　依[雙機操作手冊](docs/ward-v7/OPERATION.md)在 T35 建立金鑰，安全複製到 Isaac Sim。已有配對就沿用。
2. **啟動場景**　在 Stop 狀態執行 `start_customrobot_navigation.py`，確認物理設定、Action Graph 與 UDP 監聽後按 Play，停穩後執行 `ward_stow_arms.py`。
3. **選擇地圖**　在 T35 設定主機位址，從程式目錄執行下方指令。首次使用選新圖，已有相符地圖則選舊圖並在 RViz2 設定初始姿態。
4. **送出目標**　確認掃描貼合牆面，選擇導航方式。待面板顯示已連線且停穩，按 **Create / Select B** 調整位置和朝向，再按 **Send B**。

```bash
source /opt/ros/humble/setup.bash
read -rp "Isaac Sim 主機 IP 或 DNS 名稱： " WARD_A6000_HOST
export WARD_A6000_HOST
python3 t35_start.py --vehicle-profile ward_vehicle_profile.customrobot_v3.json
```

> 地圖選單的 `1 / 2` 是新圖與舊圖。進入控制選單後，`1 / 2 / 3` 改為 Isaac 面板、WASD、搖桿。按 `0` 停車，按 `M` 驗收或存圖，按 `Q` 結束。

## 資料如何在兩台主機間流動

```mermaid
flowchart LR
    S["Isaac Sim<br/>PhysX 與 ROS Bridge"] -->|"UDP 17662<br/>時鐘、掃描、輪角、B 點"| T["T35<br/>輪式里程計與 TF"]
    T --> M{"地圖來源"}
    M -->|新圖| L["SLAM Toolbox"]
    M -->|舊圖| A["Map Server + AMCL"]
    L --> N["導航選單<br/>Nav2 或 V66"]
    A --> N
    N --> C["控制權切換與停車檢查"]
    H["面板、WASD、搖桿"] --> C
    C -->|"速度指令"| G["Isaac Sim<br/>OmniGraph 差速控制"]
    G --> S
```

| 控制選單 | 全域規劃 | 局部追蹤與預覽 |
| --- | --- | --- |
| **4　Nav2** | Smac 2D 在代價地圖搜尋路徑 | Regulated Pure Pursuit（RPP），青藍色全域線 |
| **5　V66 2.4** | 差速 Hybrid A*，結合 EDT、Voronoi 與路徑平滑 | 自訂 RPP，綠色全域線與黃色局部煞停軌跡 |

[Isaac Sim 程式](navigation/isaac_ward/) · [T35 程式](navigation/t35/) · [演算法與速度設定](docs/ward-v7/ARCHITECTURE.md)

## 可以從現有資料確認什麼？

| 資料來源 | 可支持的結論 | 仍需驗證 |
| --- | --- | --- |
| [病房 V7 模擬錄影與紀錄](docs/ward-v7/README.md) | 該次模擬可見行車與路徑預覽 | 重新部署後的雙機導航、終點誤差與重複性 |
| [V66 2.0 離線回放](docs/VALIDATION.md) | 固定地圖上的規劃與理想運動學結果 | 輪胎滑移、定位漂移與動態碰撞 |
| [發布檔案清單](docs/ward-v7/RELEASE_ASSETS.json) | 可用檔案大小與 SHA-256 核對下載內容 | 實車性能與安全性需要獨立量測 |

目前沒有足以判定兩套導航優劣的同條件比較結果。重跑時請使用[實驗紀錄範本](docs/ward-v7/trial-template.csv)，分開記錄模擬量測、離線計算與估測。

## 開發、歷史版本與引用

- **重現舊版**　[V66 2.0 操作與原始證據](docs/V66_BASELINE.md) · [參數](docs/PARAMETERS.md) · [問題紀錄](docs/ISSUES_AND_EVIDENCE.md) · [歷史程式](archive/)
- **研究資料**　[資料盤點](docs/DATA_AVAILABILITY.md) · [實驗紀錄](evidence/) · [版本與回退](docs/VERSIONING.md) · [引用資訊](CITATION.cff)
- **參與開發**　[提交與檢查流程](CONTRIBUTING.md) · [開發規範](DEVELOPMENT_STANDARDS.md) · [變更紀錄](CHANGELOG.md)

研究引用請註明實際使用的 commit、發布標籤和資料來源。廠商模型及外部資產的使用權限須向各權利人確認。

## 雙人協作

**一個任務開一個短期分支，可自行合併或請同學審查。** `main` 保存整合版本。先在 Issue 寫下負責人、基準版本、預期行為和驗收條件。跨車型功能在兩個倉庫各開 PR，互貼連結，分別驗證。

| 工作 | 分支範例 | 審查重點 |
| --- | --- | --- |
| 開發者 A 新增演算法 | `feat/adaptive-braking` | 保留既有導航選項，確認速度限制、停車與失聯處理 |
| 開發者 B 建立測試 | `test/braking-regression` | 同地圖、起點、B 點與朝向，比較前進、倒車與停穩 |

先約定訊號名稱、單位及正負方向。兩人各開自己的任務分支，避免同時編輯同一個 USD。只改實驗輸入重跑時，用新的 session 記錄即可。

### 1. 從最新主線開始

首次使用先安裝 Git LFS 並複製本倉庫。已有本機副本可直接從第二段開始。

```bash
git lfs install
git clone https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning.git
cd Isaac_sim_sickroom_pathplanning
```

```bash
git status
git switch main
git pull --ff-only origin main
git switch -c feat/adaptive-braking
```

### 2. 修改、測試、推送

以下以修改既有檔案為例。用 `git add -p` 逐段選擇，新增檔案另用 `git add 檔案路徑`。排除金鑰、私人位址和未整理的日誌。

```bash
python3 tools/check_ward.py
git add -p
git diff --cached
git commit -m "feat: add adaptive braking as an optional controller"
git push -u origin HEAD
```

**驗收證據**　離線檢查涵蓋連結、語法和雙機設定。涉及車體控制時，依[實驗指南](docs/ward-v7/REPRODUCIBILITY.md)驗證 T35 與 Isaac Sim 的連線、TF、行進方向和停車。既有 BrakeLab 資料保留於研究分支，整合時只移入所需程式與測試。 記下測試提交 SHA、物理頻率、初速、煞停距離、Jerk 計算方式與失敗案例。分開標示模擬量測、實機量測、離線計算與估測，未測項目請明列。

### 3. 審查與合併

1. **作者**在 GitHub 選 **Pull requests → New pull request**，base 選 `main`，compare 選自己的分支。依範本附上基準比較、重跑步驟和回復方式。尚未完成可先開 Draft。
2. **互審為選用**。你們可以自由推送工作分支。若改動煞車、關節或碰撞設定，建議請同學在 **Files changed** 檢查差異並重跑關鍵案例，從 **Review changes** 選 **Request changes** 或 **Approve**。作者修正後推回同一分支。
3. **合併者**確認 `ward` 通過、討論已解決，即可自行合併。主線禁止直接推送，不要求他人核准。若有正式的變更要求，先處理再合併。若主線已更新，先用 **Update branch** 或在工作分支執行 `git fetch origin`、`git merge origin/main`，解完衝突後測試並推送。最後選 **Squash and merge**，確認標題能說明這次變更。
4. **合併後**用 **Delete branch** 清理該次短期分支，保留研究資料分支。兩人都回到本機主線同步。正式實驗另記實際驗證的提交，合併後重測再標記版本。

```bash
git switch main
git pull --ff-only origin main
git fetch --prune origin
```
