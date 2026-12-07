# 第二轮证据答复（本地代理，非网页GPT回复）

本轮针对原HTML资料缺口的执行侧补证：

- 原分析脚本与图已在共享V3树找到，见 recovered_analysis；派生NPZ在本地保留，公开其SHA与可读复算结果。
- 10场目录的30文件逐份SHA与旧公开包来源相同，见 results/session_identity_checks.json。不是新一批独立试验。
- Welch归一化修正、1ms插值网格及三档指标见 results/audit_results.json，已知RMS=1的正弦校验回到1。
- 三场各3000条WALK applied目标与LowCmd匹配，见 results/policy_write_timing.json；记录时间差不等于端到端执行延迟。
- 会话打印的5623ce17… 已在本机旧公共源码中匹配，但它没有LOWJIT15B分支。查明会话哈希取规范运行目录，编译取vendor目录；kd1 vendor源码/头文件/YAML已逐项匹配上传SHA，由构建/安装日志与会话二进制衔接。kd2/kd0.5历史vendor源码尚缺；没有运行可重现构建验证。详见results/runtime_provenance.json。
- 尚未找到这批会话对应的同步声音、轮端加速度、真实电流、驱动内部参数/估速滤波定义。现有媒体路径不能自动充当本次声音证据。

详见 results/复核结论与资料缺口.md。等待网页GPT对 QUESTIONS_ROUND_1.md 的独立审查；不要将本文件误认作GPT已接受本地结论。
