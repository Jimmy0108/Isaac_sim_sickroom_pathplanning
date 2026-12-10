# 車體與 USD 離線稽核

| 位置 | 證據與用途 |
| --- | --- |
| [CustomRobot v3](customrobot-v3/) | `ward_vehicle_audit.json` 記錄場景、關節與車體幾何查核。`ward_seated_audit.json` 記錄貼合支架階段的質量、輪組和地板。`ward_viewportfix_wheel_audit.json` 記錄 ViewportFix ZIP 的輪組、物理場景與設定。 |
| [舊模型與控制 USD](legacy/usd-upload-20261105/) | AGV_configured_v4 與 AGV_control 的屬性檢查，以及供閱讀的唯讀 USDA 摘錄。 |
| [早期車體稽核分析](legacy/vehicle-audit-1793958345813086187/) | 原車體稽核的整理與判讀。原始動態採樣仍位於 [既有實驗目錄](../../vehicle_audit_1793958345813086187/)。 |

這些輸出由不同歷史場景或 ZIP 讀取，內容反映各自的離線 USD 狀態。實機或 Isaac Sim 生效的輪地接觸與起步／煞停表現另見 [實驗索引](../)。
