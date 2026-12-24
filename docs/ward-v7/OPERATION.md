# 病房 V7 操作手冊

## 使用哪一份檔案？

從 [V7 發布頁](https://github.com/Jimmy0108/Isaac_sim_sickroom_pathplanning/releases/tag/ward-v7-2026.12.10) 取得兩個安裝包，依[重現指南](REPRODUCIBILITY.md)核對雜湊。兩台主機各有一個同名資料夾，請保留各自的程式，不要互相覆蓋。

| 主機 | 解壓後的工作目錄 |
| --- | --- |
| Isaac Sim | `Ward_V7_Isaac_20261210/`，內含場景和 `V66_T35_DualNav_Ward/` |
| T35 | `V66_T35_DualNav_Ward/`，內含 `t35_start.py` |

首次配對請在 T35 程式目錄建立 `ward_relay.key`。只將這個檔案安全複製到 Isaac Sim 端的同名程式資料夾，保留原副檔名。已有金鑰時不要重新產生。

## Isaac Sim

1. 下載病房 ZIP 並整包解壓。開啟 `Ward_CustomRobot_v3.usd`，保留同層資產和 `V66_T35_DualNav_Ward/`。
2. 在 `V66_T35_DualNav_Ward/` 放入原配對金鑰。新環境可先在 T35 執行 `python3 ward_relay.py --generate-key`，再安全地把同一份供給 Isaac Sim。
3. 啟用 ROS 2 Bridge。若網路需要 Isaac Sim 主動向 T35 維持 UDP 通路，在 Script Editor 開一個 Python 頁籤，先設當前 T35 IP。

~~~python
import os
os.environ["WARD_T35_HOST"] = "T35_CURRENT_IP"
~~~

4. 時間軸 **Stop** 時執行 `V66_T35_DualNav_Ward/start_customrobot_navigation.py`。確認 console 出現 `[WARD STABILITY] 180 Hz`、Action Graph ready 及 UDP `17662` 監聽，再按 **Play**。
5. 車停穩時執行 `ward_stow_arms.py`。等 `Travel pose reached` 再行車。建圖與導航保持同一輪 Play，平常停車用面板 STOP 或 T35 選單 `0`。

## T35 建圖

在 T35 使用 Ubuntu 與 ROS 2 Humble，安裝 Nav2、SLAM Toolbox、RViz2、NumPy、SciPy 及 PyYAML。從放置 T35 程式的目錄執行。

~~~bash
export WARD_A6000_HOST=ISAAC_SIM_CURRENT_IP
python3 t35_start.py --one-terminal --new-map \
  --vehicle-profile ward_vehicle_profile.customrobot_v3.json
~~~

`WARD_A6000_HOST` 指向 Isaac Sim 主機。T35 本身改 IP 時，Isaac Sim 的 `WARD_T35_HOST` 隨之調整。兩端使用相同場景版本，UDP 來源與目的埠依部署都為 `17662`。

Isaac Sim 讀取 `V66_T35_DualNav_Ward/ward_vehicle_profile.json`，上面的 T35 指令選用 `ward_vehicle_profile.customrobot_v3.json`。同步時比對完整 JSON 內容。修改加速度或其他欄位後，要讓兩端重新載入，再查看該輪 `runs/<run_id>/selfcheck.log`。正常情況會通過 `A6000 雙向連線與場景`、`/clock` 與 `/scan`。

選 `1` Isaac 面板、`2` WASD 或 `3` 搖桿，掃圖後停穩，按 `M` 驗收與儲存。保留地圖 YAML、其 `image:` 指向的影像及場景來源檔。要保留掃圖歷程，另保存成功產生的 `.posegraph` 與 `.data`。

## 舊圖導航

~~~bash
export WARD_A6000_HOST=ISAAC_SIM_CURRENT_IP
python3 t35_start.py --one-terminal --map path/to/ward_map.yaml \
  --vehicle-profile ward_vehicle_profile.customrobot_v3.json
~~~

用 RViz **2D Pose Estimate** 設實際位置與方向，確認雷達貼牆。按 `4` 選 Nav2，或按 `5` 選 V66。等 Isaac 面板顯示 `connected | stationary`，用 **Create / Select B** 放置目標位置及航向，再按 **Send B**。

選項 4 顯示青藍色 Smac 2D 全域路徑。選項 5 顯示綠色全域路徑與黃色局部煞停軌跡。抵達時比對目標狀態、位置、角度及停穩。結束前先停車，在 T35 按 `Q`，最後再 Stop Isaac Sim。
