# BrakeLab V6.0｜27 次先導實驗
沿用 V4 病房、輪胎、直線加速與手臂姿勢，固定世界 −X 為前進方向。依 PLAN_27.csv 逐列執行，每格一次。若變更面板速度、減速度或扭矩，請以 batch.json 實際設定為準。
## 控制方法
B0 固定輪速斜坡。B1 以即時質心 c、重力 g 及候選減速度 d，預測水平地面 ZMP 為 (cx − cz d/g, cy)。
B2 由最近 13 幀估計質心加速度及相對質心的角動量變化率，包含連桿自轉。以 F = M(a + [0,0,g]) 及地面原點力矩 T = c × F + dH/dt 得到 (−Ty/Fz, Tx/Fz)。僅替換縱向加速度來預測候選減速度，其他項沿用估計。180 Hz 下估計中心落後約 33 ms。
B1、B2 取符合六輪中心投影凸包內縮 50 mm 的最大可行減速度，上限為設定值。無可行解時記錄狀態並令該步目標減速度為零，可能延長煞停或觸發試驗中止。投影多邊形未扣除離地輪，ZMP 非力板量測。僅限模擬。
## 驗收與限制
已離線檢查合成資料、批次次序與模擬中斷續跑。尚待 Isaac Sim 實跑確認慣量讀取、姿態保持、輪胎接觸與煞停結果。
對照同一姿勢、負重下三套的實際起煞速度、停止距離、減速度、俯仰與 ZMP 邊界。samples.csv 含線上估計，stability.csv 為另行計算的質點近似。若三套均未觸發限幅，曲線可能重疊。每組一次不作統計推論。

## V6 六輪量測
每個 post-step 以實際 dt 將 PhysX 衝量換成力。每個 wheel_link 單獨對 /World/Colider_01/floor 建立接觸視圖。USD 左右名稱沿用模型，世界 −X 為前進方向。六輪均有接觸紀錄，只有兩個驅動輪有輪軸做功。
- wheels.csv 每輪每步一列。contact_report 為當步是否有法向接觸點，loaded_gt_1N 是垂直載荷是否超過 1 N。缺少回報也可能是接觸資料遺失，連續多幀搭配 links.npz 的輪心高度判斷離地。摩擦為各摩擦點向量總和，無回報時檢查 friction_patches。
- contact_points.csv 保存法向接觸點位置、分離距離及力向量，另列摩擦點位置與力，兩類點不按索引配對。只統計輪胎對地板，沒有納入底盤觸地或其他外力。
- zmp_vs_cop.csv 以水平地面上每個接觸點的垂直法向力大小加權 XY 得 CoP。總載荷不超過 1 N 時留白。對齊延遲六步的動態 ZMP，誤差為 ZMP 減 CoP，單位 mm。未因資料對齊而修改控制器。煞車段的平面誤差均方根與最大值見 contact_summary.json 以及全批 contact_index.csv。這是同一物理引擎的兩種算法交叉核對，不是實體力板校準。
- joint_efforts.csv 是各自由度軸向投影力或力矩及速度，單位 N、N·m、m/s 或 rad/s。link_wrench.csv 是連桿在子關節座標的六分量傳遞力與力矩，根連桿不代表馬達。只包含 PhysX 兩個 articulation 實際保留的連桿及自由度。
- drive.csv 以兩驅動輪軸向投影力矩乘角速度，分開積分正機械功與吸收機械功。投影量可能含其他約束或被動作用，非直接電機軸感測器。吸收機械功不能直接視為回充電量。
- 第一組完成後若靜態垂直載荷與模型重量相差超過 10%、整段缺輪胎或摩擦回報、缺少煞車比對資料或輪軸皆無功，批次暫停。檢查 batch.json 的 last_error。後續各組仍請核對 contact_index.csv 的 warnings、status 及配對數。因停止或失敗而重試的紀錄保留，請以 batch.json 的 results 路徑為最終批次。第一組未完成時需檢查其狀態。
## 電機參數可延後補
motor6.json 預設 enabled=false。無電氣參數時仍完整保存機械資料。兩輪共用直流等效模型，ratio 為電機轉速除輪速，Kt_Nm_A 為轉矩常數，R_ohm 為等效繞組電阻，V_bus 為母線電壓，gear_eff 與 inverter_eff 為傳動及逆變效率，regen_fraction 為可回收比例，效率與比例使用 0 至 1 的小數。輸入已確認規格後把 enabled 設為 true，重新開面板。也可在實驗後解壓結果，於程式目錄執行 python motor6.py "解壓後的實驗資料夾"。補算輸出在解壓資料夾內，原 ZIP 不會被改寫。
motor_estimates.csv 和 motor_estimates.json 為雙驅動輪估算。電機軸矩依齒比和功率方向換算。等效電流為軸矩除以 Kt，電功率由軸功率加銅損、變流效率及回充比例估算。未含馬達轉子慣量、空載損耗、電池動態、手臂與運算設備用電。請勿作為實測電流或整機耗電。
API 參照 https://docs.omniverse.nvidia.com/kit/docs/omni_physics/109.0/extensions/runtime/source/omni.physics.tensors/docs/api/python.html
