# BrakeLab｜雙臂負重與急煞實驗

[![V6.2](https://img.shields.io/badge/V6.2-27%20trials-22588A)](v6/results/index.csv) [![V7.1](https://img.shields.io/badge/V7.1-72%20trials-126458)](v71/results/index.csv) [![Source](https://img.shields.io/badge/Isaac%20Sim-simulation-58632B)](v71/src/HANDOFF.md)

這裡保存兩次 Isaac Sim 模擬批次，共 99 筆。每個條件各跑一次。兩批使用原病房車體，與 [OpenArm D4.1](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/tree/codex/jimmybot-openarm/robots/openarm) 分開。未收錄實機量測。

| 批次 | 控制器與方向 | 下載分析 | 檢查來源 |
| --- | --- | --- | --- |
| 2026-12-20 · V6.2 | B0–B2，前進 27 組 | [Excel](v6/results/V6_27.xlsx) · [圖表報告](v6/results/JimmyBot_V6_27.pdf) · [指標 CSV](v6/results/metrics_27.csv) | [計畫](v6/src/PLAN_27.csv) · [執行索引](v6/results/index.csv) · [接觸索引](v6/results/contact_index.csv) |
| 2026-12-21 · V7.1 | B0–B3，前進與倒車各 36 組 | [Excel 含輪載](v71/results/V7.1_72_Lift.xlsx) · [分析報告](v71/results/BrakeLab_V71_Report_Lift.pdf) · [卸載分析](v71/results/V71_unloading.pdf) | [計畫](v71/src/PLAN_72.csv) · [執行索引](v71/results/index.csv) · [接觸索引](v71/results/contact_index.csv) |

![V6.2 各姿勢及負重的速度曲線，使用模擬批次分析資料](v6/results/02_Figure6.png)

## 實驗設計

三種姿勢為收臂、前舉、側舉。左右手各 0、5 或 10 kg，總負重為 0、10 或 20 kg。初速目標 0.9 m/s，減速度設定 2 m/s²，單輪扭矩上限 5 N·m。這些數值是命令或限制。實際車身反應需從模擬紀錄取得。

```mermaid
flowchart LR
    A["姿勢、負重、方向"] --> B["選擇控制器"]
    B --> C["B0 固定減速度"]
    B --> D["B1 重心與簡化 ZMP"]
    B --> E["B2 動態 ZMP"]
    B --> F["B3 動態 ZMP 與 Jerk 限制"]
    C --> G["輪速目標"]
    D --> G
    E --> G
    F --> G
    G --> H["PhysX 模擬與量測"]
```

B3 只出現在 V7.1。動態上限急降時優先符合上限，指令 Jerk 可能超過目標。請參閱 [V6 方法](v6/src/HANDOFF.md)與 [V7.1 方法及方向定義](v71/src/HANDOFF.md)。

## 如何對齊數據

1. 用 `index.csv` 的 `group/run` 對應 `contact_index.csv` 的 `run`，再使用 `job` 查計畫。**CSV 行號與實驗次序不同。**
2. V7.1 的第 i 組與第 i+36 組配對前進和倒車。先核對姿勢、負載、控制器與方向。兩批的 `actual_Hz` 均記錄 180 Hz。
3. [V6 時序欄位](v6/results/README.txt)說明差分跨距與時間對齊。動態 ZMP 估算延遲六步，需與相同時刻的接觸 CoP 比對。不同批次的 Jerk 先核對取樣和濾波方法，再比較。
4. [V7.1 逐階段輪載](v71/results/V71_cause72.csv)與[煞車前時序](v71/results/V71_prebrake_72.csv)用來核對卸載時機。正向力降至零只能確認不承重，實際離地還要看輪地間隙。

| 資料層級 | 範例 | 使用限制 |
| --- | --- | --- |
| 模擬輸出 | 車身姿態、輪速、接觸資料、關節反力 | 只描述該次模擬 |
| 衍生計算與估測 | CoM、動態 ZMP、CoP、Jerk、幾何間隙 | 註明模型、取樣時間和計算方法 |
| [離線敏感度分析](v71/offline/V71_cpu_sensitivity.csv) | CPU 改變設定的對照 | 獨立於 72 次模擬，不加入批次平均 |

機械功與關節反力矩不能直接當作電流、電池耗電或馬達軸扭矩。缺失資料請留空。

## 下載、驗證與重跑

```bash
GIT_LFS_SKIP_SMUDGE=1 git clone --branch codex/brakelab-experiments --single-branch https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning.git BrakeLab
cd BrakeLab
python3 experiments/brakelab/check.py
git lfs pull --include="experiments/brakelab/**"
python3 experiments/brakelab/check.py --full
```

使用 Python 3.11 以上。輕量檢查不需下載大型檔案。完整檢查會讀取[雜湊清單](SHA256SUMS.txt)和兩份封存索引。若只想看報告，可將下載條件換成 `experiments/brakelab/*/results/**`。

- **V6.2**　[啟動包](v6/BrakeLab_V6_Full.zip)以 V6 病房搭配批次紀錄所示的 v6.2 程式重新封裝。依[操作說明](v6/src/START_HERE.txt)執行 AUTO 27。[保留的摘要包](v6/raw/)含每次摘要，另有[分析時序](v6/results/traces_27.csv.gz)。沒有完整原始逐幀封存，無法重建所有關節時序。
- **V7.1**　把[啟動包](v71/BrakeLab_V71_Full.zip)和[啟動程式](v71/Open_BrakeLab_V71.py)放到可寫入的 `/workspace`，或修改 ROOT。儲存目前場景並 Stop，再依[操作說明](v71/src/START_HERE.txt)執行 AUTO 72。[原始封存](v71/raw/)約 1.76 GB，另用 Git LFS 保存。
- 兩套啟動包提供重跑用的環境。公開版調整了部署路徑和校驗值，未重跑 Isaac Sim。原始封存與分析輸出各自保存，請將新試驗寫入新的 session。
