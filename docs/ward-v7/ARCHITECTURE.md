# 架構與參數

~~~mermaid
flowchart LR
    S["Isaac Sim PhysX 和 ROS Bridge"] --> T["T35 時鐘、雷達、輪編碼器與 TF"]
    T --> M["SLAM Toolbox 或 Map Server ＋ AMCL"]
    M --> N["Nav2 Smac 2D ＋ RPP 或 V66 2.4"]
    N --> W["T35 控制路由和 UDP"]
    W --> D["Isaac Sim 差速 OmniGraph"]
    N --> P["全域／局部路徑預覽"]
~~~

| 元件 | 說明 |
| --- | --- |
| Isaac 感測 | `ward_isaac_setup.py` 建 Drive 和 Sensors。物理 raycast 以 720 束、0.5°、0.10–12 m 掃描，再遮掉自身命中。 |
| 里程計 | T35 `ward_control.py:WheelOdometry.update()` 由兩輪角度增量、0.080 m 半徑和約 0.477 m 輪距積分 `odom → base_link`。 |
| Nav2 | `t35_prepare_params.py` 生成 SmacPlanner2D 和 RPP 設定。Smac 2D 用代價地圖 A* 產生 `/plan`，RPP 依前視點、曲率、障礙與接近目標調速。 |
| V66 2.4 全域 | `ward_v66_core.py` 對齊地圖、掃描與起終點，再用差速 Hybrid A*、EDT／Voronoi、整車外框取樣和平滑。倒車距離代價倍率 2.5。 |
| V66 2.4 局部 | 自訂 RPP 依曲率、朝向、輪速和障礙限速，預測反應及煞停路徑，阻塞時停止並請求重規劃。 |
| 速度 | Isaac 的線速／角速上限是 0.90 m/s 與 0.45 rad/s，線加速／減速為 0.20／0.50 m/s²。Nav2 期望 0.15 m/s、平滑器上限 0.18 m/s。V66 RPP 的模型線加速／減速讀 0.30／0.40 m/s²。 |
| 路徑回傳 | Nav2 的 `/plan` 對應當前 B。V66 發布 `/ward/navigation/v66/plan` 和 `/ward/navigation/v66/local_path`。曲線顯示於 `/World/WardNavigationPreview`。 |

兩側來源見 [Isaac Sim](../../navigation/isaac_ward) 與 [T35](../../navigation/t35)。用 `python3 ward_v66_core.py --vehicle-profile ward_vehicle_profile.customrobot_v3.json` 核對 V66 速度、倒車代價和基準版本。
