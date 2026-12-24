# 新車核對結果：vehicle_audit_1793958345813086187

這包是有效的靜態核對資料，但動態 JSON 為 []，物理 callback 為 0，沒有輪速、實際車身運動或時鐘一致性結果。recording_error=null 不等於物理運動通過；舊記錄無法分辨是匯出前尚未 Play，或 Play 後 manager view 尚未取得。

## 已確認

| 項目 | 實際讀值／結論 |
|---|---|
| 車殼長寬高 | 約 810×560×250 mm，符合新版 |
| 驅動輪半徑 | 左右均 80 mm；輪徑 160 mm |
| 驅動輪心距 | 476.966828 mm，符合 476.966833 mm 約定 |
| 萬向輪 | 四個半徑 31.5 mm、胎寬 19.262928 mm；每輪一個 Cylinder Collider |
| 六輪靜態輪底 | 相對 base_link 約 0，沒有重現 16.5 mm 的幾何高度差；不是負載接觸量測 |
| 剛體／關節 | 11／10，錨點及軸線核對通過 |
| 左右驅動 Joint | stiffness=0、damping=100、maxForce=5，設定對稱；實際輸出尚無資料 |
| 控制器 | wheelRadius=0.08、wheelDistance=0.476966833、目標車體路徑正確 |
| 有效 PhysicsScene | 只有 /World/PhysicsScene；設定 60 Hz，尚未量測時鐘步進 |

## 必須先處理：光達外參與新版不一致

實際 base_link→Lidar_2D 平移為 (-0.221750021, 0, 0.281999826) m。
新版約定為 (-0.23, 0, 0.345) m。
差值為 (+8.25, 0, -63.00) mm。

實際 z=282 mm 低於車殼頂面約296 mm，具有被本車殼／Collider 遮擋的風險。這包沒有記錄 Cube transform/size，故不把實際遮擋寫成已量測的事實；在本地新版資產中套用同一外參的離線檢查，原點落入中央車殼 Cube。新版核對器會直接檢查使用者場景中的碰撞包含關係。

操作：按 Stop，選 base_link 下的 Lidar_2D 感測器 Prim（不是外觀 Mesh），將相對 base_link 的 Translate 設成 X=-0.23、Y=0、Z=0.345 m，水平朝向依新版安裝設定 Rotate Z=180°。這是恢復新版模擬外參，並非宣稱實車光學平面已校正。保留輪徑、輪距、輪位。若 UI 的變換有其他 op／matrix 覆寫，更新核對程式會列出其來源 layer，避免改錯層。

## 核對程式自身的誤判，已修正

原報告三項 passive_caster FAIL：rear_left、rear_right、front_right swivel joint。
這三顆 stiffness=0、targetVelocity=0、damping約0.000349、maxForce=0.1。
這是零速度目標的阻尼，不等於主動要求萬向輪轉彎。原檢查把任何非零 damping 判為非被動，過於嚴格；1.0.1 已修正。

前左沒有同樣的阻尼，四輪設定不完全一致，會保留為 WARN。不憑這項差異推定左右偏行原因，也不自動改阻尼、摩擦、Drive 力矩。

參考：[OpenUSD DriveAPI 的彈簧／阻尼定義](https://openusd.org/release/api/class_usd_physics_drive_a_p_i.html)。

## 不是錯誤的值

physics:gravityDirection=(0,0,0)、gravityMagnitude=-inf 是 USD 的預設請求值：依場景 upAxis 選負方向及地球重力，不代表本次沒有重力。
參考：[OpenUSD Scene 預設值說明](https://openusd.org/release/api/class_usd_physics_scene.html)。

## 下一步

1. 以更新的 V66_VehicleAudit.py 覆蓋遠端同名檔（導航入口也會引用這份核對邏輯）。兩個入口的 PROJECT 已改為 new_car/python_nav/V66_Python_Navigation。
2. 先恢復光達的新版安裝外參，再 Run 核對器、Play。
3. 看見 RECORDING 與非零樣本數再匯出。若停在 WAITING_FOR_PHYSICS_VIEW，按 Export now 取回階段資訊，不需要盲等或修改車速。
4. 有動態資料後才可比較目標輪速、實際輪速與車身偏移；目前不能宣稱直行偏移已找到根因或修好。
