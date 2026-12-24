JimmyBot V6   20261220_124600_759977
報告第 1 頁是三控制器比較。第 2 頁的圖式參考 Serving Innovation (2026) Fig.6，僅使用本次模擬曲線。各圖另附 PNG。
metrics_27.csv 每列一組，job 為編號，kg 為每手公斤數，P0 收手、P1 前舉、P2 側舉。distance、distance_int（未校時）、int_corrected_m 以 m 表示。com 是 3.5 至 4.0 秒的平均重心高度 m。margin、rmse、maxerr、head 與 palmL/R 單位 mm。jerk_rms_1/4/9 為中心差分半跨步數。postPitch 為停後去均值 RMS，pitch 與 roll 為峰對峰角度，單位度。active 為煞車至停穩前一步期間允許減速度低於 2 的比例，與第 4 頁以非零目標步為分母的統計不同。V6 未記 B3 指令欄位，空白代表缺值。
traces_27.csv.gz 可解壓為 CSV。t 相對煞車指令秒，brake=1 是煞車段。v 速度 m/s，a 正向減速度 m/s²，jerk 加速度變化率 m/s³。x,y 是 ZMP 世界座標 m，cx,cy 是 CoP 世界座標 m，並非重心。err 為平面誤差 mm。zmp_rel、cop_rel 為相對底盤的前向位置 mm。margin 單位 mm。ax、az 為重心加速度 m/s²，Hdot_y 為角動量變化率 N·m，皆已回移六步。時間窗兩端無法計算的值留白。
其他資料表使用 V6 舊分析結果。validation 為歷史剛體重算，wheels 為六輪煞車統計，loads 僅為重載前舉三組。V6 原始連桿檔未包含於本包，未用 V7.1 代替。
