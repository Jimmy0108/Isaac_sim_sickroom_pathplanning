# 病房 V7 問題與解法

| 現象 | 證據與原因 | 處理方式 |
| --- | --- | --- |
| 上半身有空隙、轉盤外露或手臂太低 | 舊下車架和小輪占用車台，第一版實心方塊只解決高度。 | 依序做四面鏤空、中央孔與轉軸嵌入。上半身和車台 XY 置中，垂臂離地約 33 mm。行車前收臂。 |
| 地板低於世界網格、視角卡住 | 地板原上表面約 Z = −4.194 m，抬升後的相機變換及旋轉中心可能影響操作。 | 房間與車一起調到 Z = 0，恢復 Perspective 變換與焦點。串流警告的確切原因待實機比對。 |
| Script Editor 找不到 `ward_isaac_setup.py` | Script Editor 可用暫存路徑執行，原始定位方式指錯位置。 | 啟動器改從已開啟的 USD 找同層配套。Linux 命令於系統終端執行。 |
| `Relay key missing` 或必要項目 FAIL | Isaac Sim 端缺配對檔，另一次是車體 profile 拼錯。 | 兩端用同一份配對檔及 `ward_vehicle_profile.customrobot_v3.json`，核對場景 ID、profile 雜湊。 |
| `A6000 與 T35 車體設定指紋不同` | T35 曾收到 `/clock` 和 `/scan`，但 Isaac Sim 的 `linear_acceleration` 已是 0.30 m/s²，T35 選用的 profile 仍為 0.20 m/s²。 | 同步 Isaac Sim 的 `ward_vehicle_profile.json` 與 T35 指令實際選用的 `ward_vehicle_profile.customrobot_v3.json`，重新載入兩端。可依 [操作手冊](OPERATION.md#t35-建圖) 驗收。 |
| Ping 可達但 UDP 無回包 | 測得臨時來源埠無回包，固定來源埠及 Isaac 主動送包後恢復。 | T35 固定來源埠 17662，依部署設 `WARD_T35_HOST` 供 Isaac keepalive。先核對兩端 IP、socket 和 relay 日誌。 |
| RViz 閃退、地圖黑掉 | 曾出現 GLSL sampler 類型混用，另外也見過 TF 掉掃描。 | RViz 啟動器整合使用者層 shader 修正。用 `R` 重開或 `RS` 軟體渲染重開，分開查地圖、時鐘和 TF。 |
| `/map` 有兩個發布者 | 新建圖和舊圖定位工作階段同時存在時可能重複發布。 | `ros2 topic info /map -v` 核對。舊啟動器按 `Q` 結束，再開 SLAM 或 Map Server＋AMCL。 |
| Stop／Play 後輪速時間重置，導航拒絕 | 一次 scan 已到 210.983 秒，odom 還在 197.783 秒。輪速時間倒退或間隔過大時保護會拒絕積分。 | 用新 Isaac Sim Play 的時間重新啟動 T35。沿用已存地圖時，重新給 AMCL 初始位姿。 |
| `queue is full`、TF 快取錯誤／Send B 撤權 | 歷史上 map TF 約落後 0.43 模擬秒，8 筆掃描歷史只涵蓋約 0.13 模擬秒。 | T35 scan 歷史 8→160，SLAM 佇列 1→4，維持 0.6 秒時效。若再發生，以同一筆掃描時間查 `map → laser`。 |
| 連上但 Forward 沒反應 | `disabled` 代表面板沒有控制權。手動面板也曾被 LiDAR 判斷擋下。 | T35 選 1，等停穩。既有病房設定容許面板手動操作，導航持續執行碰撞檢查和逾時撤權。 |
| 選 4 有導航，Isaac 地板無線 | Nav2 的 planner_server 已發布 `/plan`，舊 relay 只轉送自訂 V66。 | T35 訂閱 `/plan` 並核對 B 點時間、路徑終點及任務狀態。Isaac 支援 nav2 和 v66，取消或逾時清線。 |
| V66 算路慢或 Send B 沒立即畫線 | 一次花 33.1 秒，其中 32.7 秒用於規劃。B 航向、近障礙和搜尋輪次都會影響。 | 看 `v66.log` 的規劃階段和模式。2.4 批次檢查碰撞與代價。B 點若遭拒絕，維持停車再選點。 |
| 起步偏轉、STOP 彈跳翻覆 | 60 Hz 紀錄中，兩輪目標相同，STOP 前右後被動轉向關節已達約 123 rad/s，後續達約 1,375 rad/s、接觸衝量約 1,168.7 N·s，底盤向上約 8.44 m/s。 | 四顆轉向軸加 0.005 kg·m² armature 與 45 rad/s 速度上限，後續採 180 Hz。已觀察過原速穩定煞停。第一個異常接觸的方向及穿透量仍待量測。 |
| 物理較穩但 FPS 降低 | 240 Hz 歷史試跑約 20→13 FPS，物理與感測圖每模擬秒有更多步數。 | 180 Hz 為後續穩定基準。調迭代或輪組前，先記錄現有 solver、步頻與即時因子。 |
| 高斯病房顆粒重 | 暗區可見取樣顆粒，高斯資產有獨立的顯示節點。 | Stage 開啟 `/World/sickroom_01`，RTX Real-Time 2.0 的 Gaussians 以 Accumulate Depth、Accumulate Albedo、48 hits 作固定鏡頭對照。 |

## 驗收與記錄

- 先看同一輪的 `selfcheck.log`、`relay.log`、`control.log`、`map.log`，導航看 `nav2.log` 或 `v66.log`。留存 run 目錄、地圖 YAML、車臂姿態、步頻和起終點位姿。
- 若復現車身抬起，以同一起點與姿態記錄偏航、左右目標與實測輪速、煞車時間和距離、車身離地及右後轉向。固定錨點、輪胎與地板有效摩擦、Contact／Rest Offset 和 solver 迭代依生效值核對。
- 翻覆片段可定位可見事件。對照 [逐步物理 JSONL](../../evidence/ward-v7/rollover/)、[Kit 偵測與時間對照](../../evidence/ward-v7/isaac-kit/) 及 [T35 工作階段索引](../../evidence/ward-v7/t35-runs/) 查輪速、接觸衝量和控制狀態。

## 2026-12-10｜Isaac Sim 重開場景後，輔助輪設定中斷啟動

- **症狀。** Script Editor 在 `[WARD AUDIT]` 後出現 `ArgumentError: Stage.GetSessionLayer(Stage)`，堆疊指向 `ward_stabilize_casters.py:53` 的 `remove_override()`。啟動在 relay 開始監聽前停止，因此 T35 即使通過網路檢查也無法完成這一輪配對。
- **原因。** 原版用 Python 全域狀態保留上一輪輔助輪覆寫及其 USD Stage。切換或重開 USD 後，Kit 可讓上一輪 Stage 失效。新版啟動時若透過舊 Stage 取 session layer，OpenUSD 的 Python 綁定會拒絕這個失效的物件。
- **立即恢復。** 完整結束 Isaac Sim 程序再開啟病房 USD，讓程序清除舊的 Python 狀態。停止時間軸後執行 `start_customrobot_navigation.py`。
- **單檔修正。** 在 `Ward_CustomRobot_v3.usd` 同一層替換 `ward_stabilize_casters.py`。新覆寫直接保存 session layer。清除新版覆寫時透過保存的 layer 移除子層，遇到舊版覆寫時只在目前 session layer 找對應的子層 ID。若寫入新覆寫失敗，移除新插入的子層。
- **驗收。** OpenUSD 25.11 離線測試通過失效 Stage、同場景重跑、切換場景、清除覆寫與 180 Hz 屬性讀回。離線測試使用替代 PhysX API。使用者重跑後確認恢復連線，T35 本機 `runs/20261210_230022_754229/selfcheck.log` 同時通過 `V7_sickroom` 雙向連線、模擬 `/clock` 和 720 束 `/scan`，其中 495 束為有限值。此輪查核確認連線與感測資料恢復。物理設定沿用 180 Hz、0.005 kg·m² 與 45 rad/s。
