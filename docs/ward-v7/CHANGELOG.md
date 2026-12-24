# 病房 V7 更動紀錄

## 2026-12-10｜病房場景與 T35 雙導航

- 整合 CustomRobot v3、六輪底盤、四面鏤空轉盤支架、病房 Z = 0 和 Perspective 視角修正。
- Isaac Sim 啟動時套用 180 Hz、四顆輔助輪被動轉向 armature 0.005 kg·m² 及速度上限 45 rad/s。歷史實跑已觀察到原速穩定煞停，整合包重新上傳後需複驗。
- T35 合併新圖與舊圖流程。固定 UDP 來源埠、加入 Isaac keepalive、修正 RViz shader 與擴充掃描歷史。保留 Nav2 Smac 2D＋RPP，新增選項 5 V66 2.4 和倒車代價 2.5。
- T35 固定 4,860 次候選檢查由 3.14 秒降至 0.73 秒。重建 B 點的一組整趟計時為 13.88→13.67 秒。原 33.1 秒案例缺精確出發姿態及即時雷達，應分別引用。
- Isaac Sim 加入 Nav2 全域線，V66 顯示全域與局部線。T35 曾做隔離 DDS 測試，Isaac 曲線以離線 OpenUSD 查核。新版兩機 Send B 待現場複驗。
- 發布資產含整合病房 ZIP、獨立 Nav2 預覽修補、導航／行車示範及翻覆片段。[問題與解法](TROUBLESHOOTING.md)

## 2026-12-10｜輔助輪啟動修正

- 修正同一個 Isaac Sim 程序內重開病房 USD 時，因上一輪 USD Stage 失效而中斷啟動的問題。保留 180 Hz 與輔助輪設定，已通過 OpenUSD 離線測試，使用者重跑後恢復連線，T35 自檢通過雙向 relay、`/clock` 及 `/scan`。[問題與解法](TROUBLESHOOTING.md)
