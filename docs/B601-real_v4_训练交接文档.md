# B601-DM `b601_real_v4` 训练交接文档（新版：两组对比实验）

> 交接目标：数据集 `b601_real_v4` 已在 `wmh` 全部制作与校验完成，下个 Agent 只需按本文件直接完成 **两组 `PI0.5 Action Expert` 训练对比实验**。

---

## 一、已就绪资产（无需重做）

- **正式数据集**：`wmh:/data/user/wangminghang/sirui_pj/b601_isaac_vla/datasets/b601_real_v4`
  - 总计 `92` 条（原始划分 `Train`: 81 条 / `28,105` 帧，`Val`: 11 条 / `4,113` 帧），`1280×720` H.264 @ 30 FPS。
  - ⚠️ **2026-12-11 19:17 已重新划分**：现在 `Train` 88 条 / `30,715` 帧，`Val` 4 条 / `1,503` 帧（详见第四节）。
  - 3 个任务：`A3`（18 条）、`B2`（58 条）、`C1`（16 条）。
  - `checks/reader_verification.json` 为 `passed`，且 `b601_real_pi05_full.sh` / `lora` / `smolvla` 三项 `check` 均已通过。

---

## 二、已敲定的训练参数与两组对比方案

- **微调模式**：`PI0.5` `--action-expert-only`（从 `pi05_base` 起步）
- **核心超参（2026-12-11 最终确认：步数 1200 → 4000，两组实验共用）**：
  - `batch_size = 32, grad_accum = 1`（等效 global batch = 32；GPU0 独占 81 GiB 时首选，单步更短。若 GPU0 被他人的 vLLM 占去大半显存、仅余 19–35 GiB，则退化为 `batch_size = 16, grad_accum = 2` 或 `8 × 4`，等效 batch 与优化轨迹不变）
  - `lr = 5e-5` 余弦衰减至 `5e-6`
  - `steps = 4000`、`decay_steps = 4000`（余弦衰减覆盖全程）
  - `warmup_steps = 250`（占 6.25%，与原 `80/1200 = 6.7%` 基本等比例）
  - `eval_freq = 200`（20 次评估）、`save_freq = 400`（10 个 checkpoint）
  - `num_workers = 2`（受主机内存限制：另有人占用 ~484 GB / 515 GB，`MemAvailable` 仅 ~25 GiB 时不要开到 4）
- **实测耗时基准**（A800 80 GB，`32 × 1`）：单步 `9–13 s`，4000 步约 `11 h`；显存峰值约 `24 GB`。

**⚠️ `pi05_gpu_guard.py` 三个必须显式给的参数（交接文档旧版写法会直接失败）**
1. 报告参数是 `--report`，不是 `--log-path`（旧写法报 `error: the following arguments are required: --report`）。
2. `--timeout` 默认仅 `180 s`，是对**子进程整体墙钟的硬性上限**，训练必然超时被杀（`Smoke process exceeded time limit`）。正式训练必须给足（如 `259200`）。
3. `--allow-shared-vram` 会注入 `B601_GPU_MEMORY_FRACTION`，其默认 `--memory-fraction 0.15` 等于把单进程锁死在 `79.25 GiB × 15% ≈ 11.89 GiB`，模型加载到 12.3 GiB 必 `CUDA out of memory`（与 batch size 无关，`8/16/32` 都是同一死点）。必须显式给 `--memory-fraction 0.85`（独占卡）或按实际余量折算。

- **两组实验**：
  1. **实验 A（`1:1:1` 等权组）**：直接使用 `datasets/b601_real_v4`（`configs/sampling.json` 已为 `1.0 / 1.0 / 1.0`）。
  2. **实验 B（`纯原始比例` 组）**：新建轻量软链接目录 `datasets/b601_real_v4_raw_ratio`（软链 `dataset/`、`provenance/`、`training/`、`checks/` 与 `configs/` 其余文件，仅将 `configs/sampling.json` 的 `task_weights` 改为训练集各任务实际帧数比）。

---

## 三、执行步骤（务必先查卡再跑）

### 第 1 步：检查空闲 GPU
启动前运行 `nvidia-smi` 选择利用率 `0%`、剩余显存充足的显卡完整 UUID（2026-12-11 12:27 实测仅 `GPU 0` `GPU-dcc14f60-792f-6662-b6bc-50a53482d881` 空闲 `34.5 GiB`，`GPU 1~4` 算力均 `100%`，**禁止中断他人进程**；若仍只有 1 张闲卡，则**先跑实验 A，跑完后再串行跑实验 B**）。

**2026-12-11 18:56 复测**：`GPU 0` 已被邻居的 vLLM 释放，`15 MiB` 占用 / `81 GiB` 空闲，可独占；`GPU 1~4` 仍是 `limingyang` 的同一个 4-rank job（`fast_rua_timing/sft_timing.py _worker`，2026-12-10 23:14 启动），SM 占用 92–96% 但**显存带宽仅 0–8%、功耗仅 79–132 W**（A800 满载应 ~250–300 W），属于 kernel 空转/同步自旋状态，**不要往这四张卡上叠任务**。


### 第 2 步：实验 A（`1:1:1` 组）`nohup` 正式训练

> 2026-12-11 18:59（CST）已启动，`GPU0` 当时 15 MiB 占用 / 81 GiB 空闲。冒烟已跳过（用户明确要求不再冒烟），直接上正式训练。

```bash
ROOT=/data/user/wangminghang/sirui_pj/b601_isaac_vla
GPU_UUID="GPU-dcc14f60-792f-6662-b6bc-50a53482d881"

RUN_A="pi05_b601_real_full_v4_eq_bs32_$(date -u +%Y%m%dT%H%M%SZ)"
nohup env CUDA_VISIBLE_DEVICES="$GPU_UUID" WORLD_SIZE=1 \
  PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
  $ROOT/environments/pi05-lora-py312/bin/python $ROOT/scripts/pi05_gpu_guard.py \
  --gpu-uuid "$GPU_UUID" --report $ROOT/logs/${RUN_A}_guard.json \
  --estimated-vram-gb 32.0 --allow-shared-vram --memory-fraction 0.85 \
  --samples 3 --interval 2 --timeout 259200 -- \
  $ROOT/environments/pi05-lora-py312/bin/python $ROOT/scripts/train_b601_real_pi05_full.py \
  --project-root $ROOT --release-root $ROOT/datasets/b601_real_v4 \
  --run-name "$RUN_A" \
  --action-expert-only --steps 4000 --batch-size 32 --eval-freq 200 --save-freq 400 \
  --lr 5e-5 --decay-lr 5e-6 --warmup-steps 250 --decay-steps 4000 \
  --grad-accum 1 --num-workers 2 --estimated-vram-gb 32.0 \
  > $ROOT/logs/${RUN_A}.log 2>&1 < /dev/null &
```

实际使用的一键串行启动器：`$ROOT/logs/v4_run.sh`（A 跑完自动接 B），日志 `$ROOT/logs/v4_run.log`。

> ⚠️ **2026-12-12 更正：上面那次 A/B 两组跑出的结果是同一次训练（采样器被原生实现覆盖，`1:1:1` 从未生效）。实验 B 恰好等价于原生行为，结果有效；实验 A 必须重跑。重跑用的带 gate 启动器见第五节 `logs/v4_a_gate.sh`。**

### 第 3 步：实验 B（`纯原始比例`）

**已完成（2026-12-11 19:17 按新划分同步更新）**：`datasets/b601_real_v4_raw_ratio` 已建好，`dataset/` `provenance/` `training/` `checks/` 与 `configs/` 其余文件均为软链，仅 `configs/sampling.json` 独立，`task_weights` 取**新训练集**口径帧数：

```json
{"1": 6160, "2": 19758, "3": 4797}
```

`training/check_release.py` 校验 `status: passed`，`task_probability_mass` 实测 `0.2006 / 0.6433 / 0.1562`（与原始帧数占比一致）。

⚠️ 注意：文档旧版写的 `A3 6568 / B2 20554 / C1 5096` 是**含验证集的全量帧数**，且划分改动前训练集口径是 `5818 / 17490 / 4797`；两处都已过时，配比必须用当前值 `6160 / 19758 / 4797`。

### 第 4 步：训练完成验收
对比两组日志中每 200 步的 `eval_loss` 曲线，分别选出最低 `eval_loss` 的 checkpoint 交付真机测试。

**但验收时须注意验证集构成**（见下节），不要只看总 `eval_loss` 选 checkpoint。

---

## 四、验证集构成与评估口径（2026-12-11 最终定稿）

**19:17 重新划分**（用户定稿）：验证集从 11 条缩到 **4 条 / 1,503 帧**，DAgger 全部退回训练集。

| 任务 | 验证条数 | episode | 帧数 |
|---|---|---|---|
| B2 (task 2) | 2 | ep25 / ep30 | 435 + 361 = 796 |
| A3 (task 1) | 1 | ep76 | 408 |
| C1 (task 3) | 1 | ep68 | 299 |

- **ep25 / ep30 就是 v3 当时用的那两条验证集**。⚠️ v3 只有一个任务（`task_id=1` = "Pick up the white block and place it on **B2**."，37 条），**`task_id` 编号体系和 v4 不同，不能拿 v3 的编号直接套 v4**（v4 的 task 1 才是 A3）。两版通过 `source_demo_id` 对齐：`20261207T121413_fffb0f62ff3d` / `20261207T121553_c5110e849686`。
- 重新划分后：**Train 88 条 / 30,715 帧**（A3 17 条 / 6,160 帧；B2 原始示教 35 条 / 16,004 帧 + DAgger 21 条 / 3,754 帧；C1 15 条 / 4,797 帧），**Val 4 条 / 1,503 帧**。B2 训练集比原划分多 2,268 帧（+13.0%）。
- **全部 21 条 DAgger 现在都在训练集，验证集里 0 条 DAgger** —— 消除了"同 session、单 rollout 污染指标"的问题。
- `lineage` 校验：4 条验证 episode 各自是独立 rollout，训练集里没有同 `source_demo_id` 的兄弟片段（已脚本校验 `NONE`）。`check_release.py` 对 A/B 两目录均 `status: passed`。

### 每次 eval 用多少帧（关键，且有两处覆盖陷阱）

`_balanced_validation_indices` 用 `VAL_FRAMES_PER_SOURCE` 按任务等分：`quota = VAL_FRAMES_PER_SOURCE // n_tasks`（余数给前几个任务）；候选帧不足时用 `rng.choices` **有放回**重采样。

本次 **600 → 每任务 200 帧**。A3 408 / B2 796 / C1 299 均 ≥ 200，所以 600 帧全是互不重复的真实帧（`replacement_for_short_tasks: False`）。

覆盖陷阱（本次踩了两次）：
1. `scripts/train_b601_v1.py` 里这个常量原值是 **20**，即**之前每次 eval 只评测 20 帧**（7/7/6），噪声极大、无法用于选 checkpoint。已改为 `int(os.environ.get("B601_VAL_FRAMES_PER_SOURCE", "20"))`。
2. 但 `scripts/train_b601_real_pi05_lora.py:_patch_base_for_real()` 会在 import 时把它**硬覆盖**成 `max(144, len(tasks)*16)`（= 144，每任务 48）。只改第 1 处会静默失效（实测 `max_eval_samples` 仍是 144）。已改为优先读 `B601_VAL_FRAMES_PER_SOURCE`，未设置时保持原 144 行为，不影响历史 run 的可比性。

启动时必须显式带 `B601_VAL_FRAMES_PER_SOURCE=600`（已写进 `logs/v4_run.sh`）。校验点：日志里 `max_eval_samples` 应为 **600**；eval batch 会被 `math.gcd(32,600)=8` 降为 8。

### 采样机制备忘

`task_weights` 是**任务级概率质量**，不是总帧数配比：`P(帧 i) = source_w/Σsource_w × task_w[t]/Σ(task_w in s) ÷ n_frames[t]`。

按新训练集 30,715 帧：1:1:1 下每任务每轮抽 10,238 帧 → A3 重复 **1.66×**、B2 只覆盖 **51.8%**、C1 重复 **2.13×**；而 `task_weights = 帧数` 时 `w_t/n_t` 为常数，等价每帧等概率采样（实验 B 权重已同步更新为 `6160 : 19758 : 4797`，实测概率质量 `0.2006 / 0.6433 / 0.1562`）。

实测抽样一个 epoch（30,715 次，`WeightedRandomSampler`）验证了上式：A3 10,193 次（0.3319，覆盖 81.2%，1.65×）、B2 10,265 次（0.3342，覆盖 40.4%，0.52×）、C1 10,257 次（0.3339，覆盖 88.1%，2.14×）。

---

## 五、`1:1:1` 为何第一次没生效（2026-12-12 修复）与重跑 gate

### 根因

`scripts/train_b601_real_pi05_full.py` 的 `full_hooks` 里，`hooks["make_dataloaders"] = distributed_loaders` 这一句**覆盖**了 `train_b601_v1.py` 中会用 `ctx.sampler` 的 `loader_factory`，而 `distributed_loaders` 直接调原生 `make_dataloaders`：

```python
# 旧代码（错误）
train_wrapped = base._ModelRows(dataset)
return orig_make_loaders(cfg, train_wrapped, eval_wrapped, step, parallel_dims)
```

原生 `make_dataloaders` 内部自建 `EpisodeAwareSampler(..., shuffle=True, seed=cfg.seed)`，即**对全部 30,715 帧均匀打乱**，从不读 `configs/sampling.json`。`train_b601_v1.py` 里的 `build_sampler / _sampling_plan` 全部正确，但这份权重**没有进入 train loader**。

铁证：A、B 两组 `eval_loss` 20 个点逐点相同、400 个训练 loss 值 `cmp` 判定 identical、4000 步 `model.safetensors` md5 完全相同（`42defa7d…34342`）。

推论：**"每帧等概率"恰好等于"按原始帧数比例"**，所以 B 组的意图被默认行为碰巧实现，结果有效；A 组跑的其实是原始比例模型。

### 修复（已落盘，含备份 `*.bak-<ts>`）

`distributed_loaders` 现在按 `loader_factory` 同一套手法拦截 `torch.utils.data.DataLoader`，只对 train loader 注入 `ctx.sampler`，**eval loader 保持原生路径不动**（保证两组评估帧集完全一致）：

```python
def dataloader(data, *args, **kwargs):
    if data is train_wrapped:
        kwargs.update(sampler=ctx.sampler, shuffle=False)
        ...
    return original_class(data, *args, **kwargs)
```

配套：`B601_DEBUG_TASK_MIX=1` 时在 collate 里统计真实 batch 的任务比例（需 `--num-workers 0`，否则计数分散在各 worker 进程）。启动成功时会打印
`[sampler] train loader: replacing native EpisodeAwareSampler with manifest-weighted WeightedRandomSampler (num_samples=30715)`。

### 重跑 gate（`logs/v4_a_gate.sh`）

串行四段，全程无人工介入：

1. **等卡**：轮询 5 张卡，要求 `memory.free ≥ 30000 MiB` 且 `utilization.gpu ≤ 20%`，同一张卡连续 3 次采样满足才动手（不去抢别人算力）。
2. **30 步冒烟**：`bs32 × accum1`、`num_workers=0`、`B601_DEBUG_TASK_MIX=1`、`eval/save_freq=1000`（不产 ckpt）。
3. **硬 gate**（`scripts/check_mix_smoke.py`，任一不过即拒绝启动）：
   - 日志出现 `[sampler] … replacing native …`；
   - 真实 batch 三任务占比都落在 `[0.29, 0.38]`（原生采样是 `0.20/0.64/0.16`，必然出界，这是判别力最强的一条）；
   - `OutOfMemoryError` 计数为 0；
   - 进度完整到 `30/30`。
4. **全长 4000 步**：参数与 B 组完全一致（`steps 4000 / decay 4000 / warmup 250 / lr 5e-5→5e-6 / bs32 / accum1 / eval 200 / save 400 / VAL_FRAMES=600`），run 名 `pi05_b601_real_full_v4_eq_bs32_val4_samplerfix_<UTC>`。

日志：`logs/v4_a_gate.log`（流程）、`logs/<SMOKE>.check.txt`（gate 判定）、`logs/<RUN_A>_guard.log`（训练）。

### 离线预验证结果（2026-12-12 04:30，未占 GPU）

| 检查 | 结果 |
|---|---|
| `len(train)` / `sampler` | 30,715 / `WeightedRandomSampler(num_samples=30715, replacement=True)` |
| 权重按任务聚合 | `0.3333 / 0.3333 / 0.3333`（完全等权） |
| 实抽 30,715 次 | `0.3319 / 0.3342 / 0.3339`，覆盖率 81.2% / 40.4% / 88.1% |
| 真实 DataLoader 10 batch（8 workers，仅取 `task`） | `0.397 / 0.300 / 0.303`（n=320，σ≈2.6%）→ 1:1:1 成立 |
| 验证集原生选择 | val 1,503 帧（A3 408 / B2 796 / C1 299）→ `max_eval_samples=600` → 每任务前 200 帧，两组一致 |

### 结论口径

- **B 组（`rawratio`）无需重跑**，其 ckpt 就是"原始比例"基线。
- **A 组必须重跑**，旧 A 的 20 个 ckpt 全部作废（等于 B 的副本）。
- 对比 A/B 时，两组的 eval 帧集、`VAL_FRAMES_PER_SOURCE`、步数与 lr 曲线完全一致，唯一变量是 `sampling.json`。
