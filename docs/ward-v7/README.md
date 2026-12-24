# 病房 V7｜CustomRobot v3 與 T35

整合快照為 2026-12-10。Isaac Sim 執行病房、車輛物理及 ROS Bridge。T35 使用 ROS 2 Humble 執行 SLAM、AMCL、Nav2 或自訂 V66。兩端以 UDP relay 交換資料。

| 要查看的內容 | 入口 |
| --- | --- |
| 重現流程、驗證範圍與紀錄表 | [實驗指南](REPRODUCIBILITY.md) |
| 場景 ZIP、畫線更新、實驗影片 | [GitHub Release](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/tag/ward-v7-2026.12.10) |
| 安裝、配對、新圖、舊圖和 Send B | [操作手冊](OPERATION.md) |
| 連線、RViz、建圖、翻覆和無畫線 | [問題與解法](TROUBLESHOOTING.md) |
| 翻覆原始 JSONL、T35 日誌、地圖與稽核資料 | [實驗資料索引](../../evidence/ward-v7/) |
| 程式入口、ROS 資料流及導航演算法 | [架構與參數](ARCHITECTURE.md) |
| 版本進度與實測範圍 | [更動紀錄](CHANGELOG.md) |
| 發布檔案用途與雜湊 | [發布資產清單](RELEASE_ASSETS.json) |

病房 V7 對應 [Isaac Sim 啟動來源](../../navigation/isaac_ward) 和 [T35 來源](../../navigation/t35)。純 Python V66 2.0 重現入口見 [歷史基線](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/tree/v66-2.0-repository-baseline)。

12 月 10 日的導航示範可看到 Isaac Sim 地板上的青藍色 Nav2 路徑。此為當次畫線和行車的視覺證據。重新安裝發布包與目標抵達誤差各依驗收紀錄。
