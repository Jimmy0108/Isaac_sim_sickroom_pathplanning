# 提供的兩份舊 USD 檢查

唯讀檢查；沒有改動輸入。以 Blender bundled pxr 開啟二進位 USDC，未執行 Isaac Sim / OmniGraph。

## 車體 AGV_configured_v4.usd

- defaultPrim=/Root，Z-up，metersPerUnit=1。無外部 reference、payload 或 sublayer，模型與設定可完整檢查。
- 11個RigidBody，全部設在link Xform；質量base=60kg、驅動輪各2kg、轉向支架各0.5kg、萬向輪各0.3kg。ArticulationRoot在base_link。
- 10個RevoluteJoint：2驅動、4轉向、4滾輪。轉向Z，滾輪Y。
- 24個CollisionAPI，全在Mesh。僅5個輪地碰撞：缺少front_left_caster_wheel_link下方的左前萬向輪Collider。
- 驅動輪關節：damping100、stiffness0、maxForce5。四轉向關節未記錄DriveAPI。不能當成後來Python暫存修正後的有效狀態。
- 舊驅動輪錨點Y=±0.257m，Z=0.09m；萬向輪安裝X=±0.3m、Y=±0.19m、Z=0.065m；滾輪localPos0=(-0.016,0,-0.035)m。與V6.6不符，需重算。
- 有OmniLidar Lidar_2D與外觀Lidar_Visual；新模型的光達外觀不會自動繼承感測器。

## 控制 AGV_control.usd

- defaultPrim=/Root。控制圖含OnPlaybackTick、DifferentialController、ArticulationController、ArrayNames。
- wheelRadius=0.09、wheelDistance=0.514。新V6.6應改0.08、0.4769668332689978；Python odom也須同步。
- targetPrim=/World/TZAGV_B02_vendor_v4/TZAGV_B02_root/base_link。若主場景是/World/AGV_configured_v4/TZAGV_B02_vendor_v4/TZAGV_B02_root/base_link，此外部絕對路徑不吻合。主場景可能有override；兩個提供檔案本身無法證明主場景最後有效值。
- ArrayNames input0只有customData omni.graph.attrValue=left_wheel_joint，沒有真正default token值；input1有default right_wheel_joint。遷移時應明確寫入兩個有效名稱，而非依賴UI中繼資料。
- exec以OnPlaybackTick驅動，dt沒有顯式連接。此為檔案內容，不代表已實測錯誤；物理callback/Python外部修正不在本檔。

## 結論

可沿用：link/關節命名、父層RigidBody+子層Collider架構、兩節點差速控制鏈。

必須更新：新幾何、六輪Collider與位置、10關節錨點、wheelRadius/Distance、targetPrim、有效jointNames、感測器外參。質量數值可作舊基準，COM/慣量不得盲目複製。

尚未驗證：PhysX落地/接觸、輪速與方向、穩定性、感測器輸出、導航。

不可直接將geometry-only V6.6覆蓋AGV_configured_v4並期待可運作。此次發現也說明舊USD未包含所有過去session/Python修正。
