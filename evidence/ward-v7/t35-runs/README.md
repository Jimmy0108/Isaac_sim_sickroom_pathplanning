# T35 連線、建圖與導航工作階段

來源為 T35 病房專案的 `runs/`。從 [run-index.csv](run-index.csv) 用原始 `run_id` 找到壓縮包內的 `runs/<run_id>/`。索引中的 PASS／FAIL 欄是 `selfcheck.log` 的行數，導航是否抵達仍以每輪控制與導航日誌為準。

| 壓縮包 | 內容 |
| --- | --- |
| [t35-runs-20261122-20261128.tar.gz](t35-runs-20261122-20261128.tar.gz) | 16 輪早期 ROS 2、地圖與導航測試，117 份檔案。 |
| [t35-runs-20261208-20261210.tar.gz](t35-runs-20261208-20261210.tar.gz) | 34 輪病房配對、RViz、SLAM、Nav2 與 V66 測試，334 份檔案。 |

- 先讀 `selfcheck.log` 與 `relay.log` 查 profile、連線和感測資料，再讀 `control.log`、`v66.log`、`nav2.log`、`map.log` 或 `rviz.log` 查各階段。
- `session.json` 和生成的 `v66_nav2.yaml`、`v66_slam.yaml` 可追查每輪實際配置。保留了三輪的 `v66_ward_map.yaml`、地圖 `.pgm` 與 SLAM Toolbox `.posegraph`／`.data`。
- `20261210_214058_433558` 有設定指紋不一致的失敗。最新修正後查核在 `20261210_230022_754229`，通過 `V7_sickroom` 雙向連線、模擬時鐘及 720 束掃描。早期 profile 拼字與連線自檢對照另存於 [t35-live-check.log](t35-live-check.log)。

發布副本以 `/T35_HOME`、`/workspace/WORKSPACE_ID` 及 `LAN_HOST` 代替主機路徑和內網位址。索引列出每輪受此處理的檔案數。地圖影像和姿態圖二進位檔保留原始位元組。若 YAML 中出現舊主機絕對路徑，移植時應改成當前環境的對應路徑。完整來源仍在 T35 專案。
