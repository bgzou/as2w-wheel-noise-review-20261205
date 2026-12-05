# 归档：lowjit15b 部署包（2026-12-03，基线版本）

> 用户明确要求：**这是一个基线的部署版本，只归档、不合并进当前工作树**。
> 归档时间 2026-12-04 15:5x。归档人：本会话。

## 1. 文件与校验

| 项 | 值 |
|---|---|
| 包 | `deploy_lowjit15b_20261203_READY.tar.gz`（27.0 MB） |
| 包 SHA256 | `770c7e3cacab52d1dbde2d3e4fb47fdb022e5d2f22e6c36d2f3dc2fc18715b3b`（与微信收到的原件逐字节一致） |
| 来源 | 微信接收：`<LOCAL_PATH>`（2026-12-04 15:44） |
| 解包位置 | `_extract\deploy_lowjit15b_20261203_READY\`（482 文件，`tar` 0 错误） |
| 包内自校验 | `SHA256SUMS.txt` 复验 **481/481 OK，0 不符** |

## 2. 这是什么（取自包内 `MANIFEST.json`）

```
schema         as2w-deploy-package/1
created_at     2026-12-03T15:42:04
policy_id      lowjit15b
deploy_name    lowjit15b
package_status READY
model_version  as2w-f35s44-lowjit-scurve-20261203
policy.onnx    7686c4121c058ceb2ed8299917d360c65322d70c960a73f5bb513f6da4a4c6c1  (785,078 B)
deploy_yaml    tree/models/lowjit15b/deploy.yaml
base_tree      cpp_deploy-as2w  sha256_manifest 4a2ed7b456b20eacd15f37a25b2b907f9b956a224e0cfa4288b6fafd188a493a
```

即：**f35s44 的 lowjit（低抖动）+ s-curve 版本**，交付方标记 `READY`，自带 `evidence/`（parity / sim2sim / x86 build+ctest+audit 日志）与 `kit/`（部署方启动套件）。

目录结构：

```
MANIFEST.json           2,571 B
README_交接.md            839 B
SHA256SUMS.txt         51,251 B
evidence/               parity.json / sim2sim.json / x86_build.log / x86_ctest.log / x86_audit.log
kit/                    run_outdoor_session.ps1 / wifi_entry.ps1 / 启动_USB.cmd / 启动_WiFi.cmd /
                        固定CPRO_IP.cmd / 拉取日志.ps1 / deploy.txt / cpro_find.ps1 / set_cpro_static_ip.ps1
tree/                   完整 cpp_deploy-as2w 源码（461 文件，含 models/lowjit15b）
```

## 3. 与当前工作树的关系（**重要：不要整包覆盖**）

把包内 `tree/` 与 `部署参考\cpp_deploy-as2w`（本树，含 getup14 工作）逐文件比较：

| 项 | 包内 tree | 本树 |
|---|---|---|
| 文件数（已排除 build/ dist/ field_logs/ __pycache__） | 461 | 352 |

**两边是平行分支，不是超集关系：**

- **包里独有**（本树没有）：`deploy/robots/as2w/getup1130/`、`getup1201/`、`getup1201v2/`、`hs6100/` 等 → 本树缺这些策略。
- **本树独有**（包里没有）：`deploy/robots/as2w/getup14/`（本次摔倒恢复 v1.4 集成成果）、`f12/`、`f35s44/`、`models/getup14/`、`tools/run_getup14_field_session.sh` → **包内不含 getup14**。
- **两边都有但内容不同**（抽样前 20）：`CMakeLists.txt`、`common/as2w_publish.cpp`、`b14000/*`、`land/*`、`models/b14000/deploy.yaml`、`models/land/*`、`tools/build_on_cpro.sh`、`tools/package_for_cpro.ps1`、若干 `run_v66*` 会话脚本。

**结论**：本包应作为**独立基线**保存使用（它自带完整 tree + kit，可单独部署 lowjit15b）；**不要**把 `tree/` 覆盖到当前树，否则会丢 `getup14`、`f12`、`f35s44` 等本树内容；反之也不要把本树覆盖进去。

## 4. 怎么用它（独立基线）

```powershell
cd <本目录>\_extract\deploy_lowjit15b_20261203_READY\kit
.\启动_WiFi.cmd        # 或 启动_USB.cmd；只读 DryRun 用 -go 之外的形式
```

包内 `evidence/` 可直接作为该基线的验收凭证（parity / sim2sim / x86 CTest / audit）。

## 5. 现场反馈（用户口述，2026-12-04）

> "最新的这个版本测试下来很不错。"

（未提供具体会话目录，故本条只记结论，不指向 `field_sessions` 证据。）

## 6. 未做的事

- 未把 `tree/` 合并进当前树（按用户要求：仅归档为基线）。
- 未改动 CPRO 与本树任何文件。
- 未重跑包内 evidence 的 parity/sim2sim（用户要求不做第 3、4 项）。

---

## 7. 构建脚本（2026-12-04 追加，来源服务器 /root/as2w_deploy_build）

从 4090 服务器 `/root/as2w_deploy_build` 取回该基线的**全部构建/打包脚本与日志**，存放于 `build_scripts/`（28 个文件，约 93 KB）。这些文件与成品包的 `MANIFEST.json` `created_at=2026-12-03T15:42:04` 时间戳吻合，可确认就是这条包的产地。

关键脚本（按 12-03 当天执行顺序）：

| 文件 | 作用 |
|---|---|
| `add_scurve_policy.py`（12.5 KB） | 新增 s-curve 策略（lowjit15b 的核心改动入口） |
| `complete_scurve.py`（7.0 KB） | 补全 s-curve 接线 |
| `finish_scurve_wiring.py` | 收尾接线 |
| `fix_selection_branch.py` | 修策略选择分支 |
| `fix_no_slew.py` | 去掉 slew 限制（"lowjit/低抖动"这一版的关键） |
| `wire_lowjit.py`（11.4 KB） | lowjit 策略接线 |
| `make_yaml.py` / `export_onnx.py` | 生成 `deploy.yaml` / 导出 ONNX |
| `fix_cmake.py` / `fix_dup.py` / `fix_pp_chain.py` | CMake 与链路修补 |
| `parity.log` / `run_parity.py` | parity 对拍记录与脚本 |
| `kit.log` / `fill_kit_readme.py` | 部署方 kit 生成与 README 填充 |
| `pkg.sh` / `pkg.status` / `pkg_lowjit1{4,5}.log` | 打包脚本与 lowjit14/15 两次打包日志 |
| `b15b.sh` / `b15b.log` / `b15b.status`、`build15.sh` / `build_lowjit15.*` | 主构建入口与状态 |

**追溯结论**：lowjit15b = 在 f35s44 树上依次做 `s-curve 策略 → 接线 → 选择分支 → 去 slew → YAML/ONNX → CMake 修补 → parity → kit → 打包` 得到，最后由 `pkg.sh` 打出 `deploy_lowjit15b_20261203_READY.tar.gz`。要复现或改版，直接看这些脚本即可，不必再问交付方。

> 取回方式：服务器 `cd /root/as2w_deploy_build && tar -czf /tmp/lj15b_scripts.tar.gz *.py *.sh *.log *.status` → `scp` → 本地解包；服务器临时 tar 已删除，未改动服务器任何原始文件。