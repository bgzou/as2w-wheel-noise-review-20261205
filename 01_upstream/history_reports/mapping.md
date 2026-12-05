# AS2-W DDS 映射与符号审计（2026-11-23）

**触发：**用户现场看到给 RISE63 起身时腿“往外翻”，而 11-23 首版 MuJoCo 回放（用 `hip −1`）渲染成“往内收”，质疑
hip sign 标定。本审计逐层核对 训练资产 → 策略 I/O → deploy.yaml → 控制器序映射 → map 文件 → DDS 槽位/符号。

**范围：**纯离线审阅与本机/服务器复算。**未连接 CPRO、未发任何 LowCmd、未改任何部署二进制或 map 文件。**

---

## 0. 结论摘要

| 层 | 结论 | 状态 |
|---|---|---|
| DDS 槽位（哪个槽是哪个物理关节） | FR=(0,1,2)、FL=(3,4,5)、RR=(6,7,8)、RL=(9,10,11)，轮 FR/FL/RR/RL=12/13/14/15 | **一致，无问题** |
| 轮-腿配对 / 左右侧 | 轮 `k+12 ↔ 腿 k`；12/14 右、13/15 左 | **一致** |
| 零位 offset | hip 四轴 \|zero\|≤0.23°，thigh ≤0.003 rad，calf 旁证 +0.011 rad；map 填 0 | **可接受** |
| IMU 四元数 | wxyz、body→world，已只读验证 | **一致** |
| 关节顺序（按类型 ↔ 按腿） | URDF / MuJoCo / deploy.yaml / 控制器 Pol2Cfg 四者可对齐；RISE63 parity obs 2.7e-7 | **一致** |
| **hip 符号** | map 写 `−1`；11-21 V2 审计判定 `+1`；现场观感支持 `+1` | **冲突——唯一实质风险** |
| thigh / calf / 轮 符号 | `+1`，厂站立 raw(0.60/−1.24) 与 reset pose(0.65/−1.3) 同号直接吻合 | **一致** |

**结论：部署脚本的参数、槽位、顺序没查出问题；问题集中在 `config/r152_measured.map` 的 hip 符号这一格数据。**

---

## 1. 为什么这个错误很难被发现

`deploy/robots/as2w/common/as2w_publish.cpp` 里同一个 `sign` 同时用于两个方向：

```cpp
// 观测（L645）
q_model = map[i].sign * (feedback.q() - map[i].zero);
// 命令（L854）
out.q() = axis.sign * targets.motors[i].q + axis.zero;
```

于是符号一旦反了，**观测镜像 + 命令镜像同时发生**，闭环内部仍然自洽：

- 目标为 0 时完全看不出来（`cmd_raw = sign*0 = 0`）；
- 策略给出非零髋目标时（抬前轮、侧移），实机朝镜像方向动；同时策略看到的髋也是镜像的，
  等于喂给网络一个“左右/内外翻转”的姿态，持续产生反向修正；
- 所有离线验收——parity、sim2sim、CTest、offline audit、PD 一致性（`kp·(tgt−q)≈tau` 对整体反号不敏感）——
  都在**同一套被镜像的坐标**里自洽，因此全绿也不代表符号对。

这正是 V2 文档 `01_SIGN_TIME_QC.md` 记录的教训：“a1/a2 曾套用历史实机 clip 的 hip sign=−1，
导致模型坐标整体镜像，且 PD 一致性检验无法发现。”

---

## 2. 四层资产实际值（核对用）

| 层 | 文件 | 髋轴 | thigh/calf/foot 轴 | 髋偏移 | 限位 |
|---|---|---|---|---|---|
| Isaac Lab 训练 | `as2w-unitreestyle/assets/as2w/as2w.urdf` | `(1,0,0)` ×4 | `(0,1,0)` ×12 | ±0.06 / ±0.1054 | hip ±0.785、calf [−2.7677,−0.8133] |
| MuJoCo（交付/回放） | `.../assets/as2w/scene.xml`、`as2w_scene_mesh.xml` | `(1,0,0)` ×4 | `(0,1,0)` ×12 | 同上 | 同上 |
| 部署 yaml | `models/rise63/deploy-hold15-candidate.yaml` | 按类型序 `FL,FR,RL,RR` × hip/thigh/calf + 轮 | | | |
| 策略 I/O | `as2w-unitreestyle/common/environment.py` | action/obs 按 `LEGS + WHEELS` 常量顺序，用 `joint_ids` 抽取 | | | |

训练侧是**直接从 URDF 生成**（`UrdfFileCfg`），MuJoCo 场景的关节名/轴/偏移与 URDF 逐项一致，
所以“模型坐标”在 Isaac 与 MuJoCo 之间是同一个东西。**训练与仿真之间不存在第二套符号。**

FK 核对（MuJoCo，单位 rad）：`FL_hip +0.2` 使 FL 脚往 `+y`（左、外）移 0.082 m；`FR_hip +0.2` 使 FR 脚往 `+y`（左、内）移 0.086 m。
即 **模型约定：髋 + 对左腿=外摆、对右腿=内收**，这是由 URDF 轴决定的，无争议。

---

## 3. hip 符号的证据冲突

### 支持 `−1`（2026-11-09 G1 人工标定，现行 map）

- 现场人员把 FL 髋往“里”推，raw q 增大到 +0.787 停在止点；URDF 内收止点为 −0.785 ⇒ sign = −1。
- 四轴 hip 内外止点八次读取一致，标尺校验 DDS 跨度/URDF 跨度 0.998–1.004。
- 见 `部署参考/cpp_deploy-as2w/config/r41_measured_identity_sign.md`。

### 支持 `+1`（2026-11-21/22 V2 根因审计 + 现场观感）

1. **物理锚：悬空重力下垂方向。** sign=+1 时模型坐标 −0.052 与闭环仿真收敛 −0.0524、力矩 +2.77 vs +2.88 Nm 一致；
   悬空重力残差从 ±6 Nm 降到 0.02–0.46 Nm。
2. **官方目标对称性。** 原厂 `ai_stand_up` 原生目标 FL/RL `−0.15`、FR/RR `+0.15`。
3. **现场观感。** 11-20 RISE63 起身时腿是外翻的；实测站立 raw 髋 `FL +0.192 / FR −0.189`
   在 +1 下正是外翻位形，在 −1 下镜像成内收。
4. 文档原文：“V2 hip 符号修正（本套关键修正，Phase D 定案）：hip 模型坐标 = 原生值不反号（sign=+1），
   与历史 clip 的 hip sign=−1 相反。”
   位置：`GPUFREE服务器/06_交付与报告/交付/仿真同事交付包_20261122/10_sim2real_bundle/docs/as2w_v2_simreal_rootcause_20261119/00_SOURCE_AND_CONTRACT.md` §2。

### 我的复核结论

- 两种符号都能给出**左右对称**的站姿（raw 髋本来就左右反号），所以“对称性”不能作为判据，
   V2 文档里“sign=−1 会得到非对称位形”的表述不成立；能判据的只有**物理方向**。
- 在物理方向上，V2 的重力锚 + 现场观感一致指向 `+1`；G1 的 −1 依赖当时“往里推”这一口头标签。
- 因此：**当前 map 的 hip −1 很可能与这台机器 11-19 之后的固件/发布端不一致。**
  但我不建议在没有一次独立物理判定前直接改 map。

---

## 4. 影响面（哪些东西读这张表）

`tools/run_*.sh` 全部显式传 `config/r152_measured.map`：

- 发布端：`r152`、`r214`、`r1199`、`r2000a`、`r4000`、`rise63`、`t15`、`armd`、`getup1199`、`hipdiag`；
- 对应 CMake 的 offline audit 也把该文件路径写死；
- 只读 shadow（r41/r152/r214）命令行帮助里写的是 `calibrated.map`，实际入口仍走 `r152_measured.map`。

**改这一个文件会影响所有策略的状态解码与命令生成**，所以它是“硬件合同级”改动，不能顺手改。

好消息：map 是**运行时参数**，不是编译进二进制的。换 map 不需要重编二进制，但每个策略都要重跑
offline audit + 记录，且必须重新做一次受控实机姿态确认。

---

## 5. 当前版本 sign 列表（按 11-23 复核，hip 取 +1）

```
# 关节名   DDS槽  sign  zero
FL_hip      3     +1    0
FR_hip      0     +1    0
RL_hip      9     +1    0
RR_hip      6     +1    0
FL_thigh    4     +1    0
FR_thigh    1     +1    0
RL_thigh   10     +1    0
RR_thigh    7     +1    0
FL_calf     5     +1    0
FR_calf     2     +1    0
RL_calf    11     +1    0
RR_calf     8     +1    0
FL_foot    13     +1    0
FR_foot    12     +1    0
RL_foot    15     +1    0
RR_foot    14     +1    0
```

即 **16 轴全部 sign=+1、zero=0（模型坐标 = 原生值）**。thigh/calf/轮本来就是 +1，这一点无争议；
hip 由 −1 改为 +1 是本审计的修正项。

**证据等级：**thigh/calf/轮 +1 = 强（厂站立 raw 与 reset pose 同号直接吻合）；
hip +1 = 中（V2 重力锚 + 现场观感 + 与 thigh/calf 同一“原生值”假设），仍缺一次直接物理判定。

---

## 6. 零风险判定方法（建议先做这个，再动 map）

**照片法（不发任何命令）：**

1. 狗用原厂 `ai` 站立；
2. 正面拍一张，量四轮着地点的横向间距 `W_wheel`；
3. 与四个髋枢轴的横向间距 `W_hip`（模型值 ≈ 0.12 m，加轮偏置后轮心零位 ≈ 0.44 m）比较：
   - `W_wheel` 明显大于零位 ⇒ 外展 ⇒ **hip sign = +1**；
   - `W_wheel` 明显小于零位（轮往里收）⇒ 内收 ⇒ **hip sign = −1**。

**动作法（需现场当次明确同意，且只允许轮子离地/吊装）：**
经部署链路下发一个很小的髋目标（如 0.05 rad），看腿往“外”还是往“内”动。这条会真实驱动电机，
不属只读，必须单独许可。

在判定完成前，建议：依赖髋方向的运动（RISE63 B、R214 侧移、R2000A 侧移）保持暂停；
`config/r152_measured.map` 保持原样，不改、不复制成别的名字悄悄用。

---

## 7. 待办

1. 照片判定 hip 方向（用户/现场，零风险）。
2. 若 +1 成立：新建 `config/r152_measured_v2.map`（hip +1），旧文件保留；所有策略重跑 offline audit。
3. 把 `config/r41_measured_identity_sign.md` 与根 `AGENTS.md` 的 hip −1 表述标注“已被 11-21 V2 推翻，待物理复判”，
   避免再被引用（本轮未改，避免与现行 map 产生新的不一致）。
4. RISE63 A/FixStand 的实测髋 ±0.19 与 delivery reset pose 髋 0 的 0.24 rad 偏差是**另一个问题**
   （站姿目标/增益），与符号问题独立，需单独查。
