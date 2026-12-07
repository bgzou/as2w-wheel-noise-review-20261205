# 第二轮：找回分析脚本后的复核（2026-12-07）

旧评审锚点 f6ba89cbf9ce21c8f704695ea82c4ec96ac5b309 完整保留。本目录新增补证，不是运行发布或根因验收。

先读 [复核结论与资料缺口](results/复核结论与资料缺口.md)、[修正频带指标](results/corrected_band_metrics.csv)、[诊断记录时差](results/policy_write_timing.json)。

- recovered_analysis：找回的 a1–a26 及变体、4张原图，保留算法，仅脱敏路径；**原图与原算法包含已确认错误，请勿当修正后的图。**
- results：原始数据核同、源身份候选、复算数值、GPT报告文本和逐项评议。
- source_candidates：原交付、kd1 vendor工作副本及与会话打印SHA一致的旧公共源码。后者不是LOWJIT15B构建输入；kd1 vendor输入已与上传SHA匹配，再由构建/安装/会话二进制串联。详见results/runtime_provenance.json，不能只看一个源SHA就认定二进制来源。
- build_records：构建/安装/dry-run留痕；不能用“构建通过”替代源身份匹配。
- tools：只读复算脚本。原始大日志仍位于父快照 03_field_logs，不再重复上传。

NPZ派生缓存仅保留在本地，网页评审应读取 JSON/CSV/文本；原始数值已在父快照无损分片发布。自行复算时，先依原库 reassemble.py 重组日志，然后把 recovered_analysis/a1_load_overview.py 的 ROOT 改为本地 field_sessions，运行生成 cache_*.npz（不要对原证据目录执行写入）。设置 AS2W_AUDIT_CACHE 指向派生缓存和原脚本所在目录、AS2W_AUDIT_RAW 指向 field_sessions，再运行 tools 下的两个只读复算脚本。输出写在 tools 目录。依赖 Python、NumPy。

SHA256SUMS.txt 覆盖本增量目录所有交付文件（清单自身除外）；MANIFEST区分源SHA和公开脱敏后SHA。初批100份复制取证清单在results中，之后补入3份上传日志及1份旧公共源码，其SHA见provenance/源码候选。NPZ和原始数据不重复发布，部分变更文档只保留本地。新增目录中没有模型/ELF/SDK分发。

未找到本次同步声音/轮端加速度/内部电流；kd2/kd0.5历史vendor源码仍未逐字节取回。媒体清单只是路径检索，不代表观看或听取了全部视频。所有结论使用CONFIRMED/OBSERVED/INFERRED/UNKNOWN与具体文件路径；不以闭环谱或模型残差宣称已识别机械声源。
