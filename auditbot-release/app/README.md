# AuditBot 应用

完整安装、启动和目录说明见 [仓库 README](../README.md)。

- [场地内导航与按需搜索](FREE_NAVIGATION.md)
- [期末巡检、目标定位、断联保护与视觉审计](FINAL_DEMO.md)
- [自动重规划与全场找杯演示](REPLANNING.md)
- [基础前进与转角](BASIC_SKILLS.md)
- [急停诊断](STOP_DIAGNOSTICS.md)
- [实车部署与语音](../docs/DEPLOYMENT.md)

`brain/config.yaml` 用于孪生；`brain/config_exhibit.yaml` 保存当前实测场地配置。
配置中 `real.map_yaml`、`real.survey_file`、`real.detector_model` 的相对路径以 `app/` 为基准。
