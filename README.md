# wmr-energy-control

轮式移动机器人（WMR）**能量感知预测控制**模块库，MATLAB 实现。

把差速底盘、直流母线、双电机 FOC 和上层控制器拆成独立模块，每个模块有自己的参数默认值和验证记录。想研究"电池电压波动 / 轮滑对控制性能的影响"时，可以直接拼装整条链路，不需要从零写被控对象。

## 模块

| 目录 | 内容 |
|---|---|
| `models/battery_dc_bus/` | 电池 / 直流母线动态 |
| `models/spmsm_drive/` | 表贴永磁同步电机 dq 模型 |
| `models/foc/` | 电流环 FOC |
| `models/coupled_plant/` | 机电磁耦合被控对象 |
| `models/differential_drive/` | 差速运动学 + 轮滑 |
| `controllers/outer/` | 上层预测控制器与参考轨迹 |
| `experiments/` | 批量实验、收敛性、灵敏度分析脚本 |

每个子目录带一份 `VALIDATION.md`，记录该模块当前验证到哪一步。

## 快速开始

```matlab
addpath(genpath('models'));
addpath(genpath('controllers'));

p = default_coupled_plant_params();
sim = simulate_closed_loop(20, "B0", scenario, p);
```

批量运行：

```matlab
run_batch_experiments
```

## 重要说明

- 所有输出的 `evidence_label` 均为 `SIMULATED`——这是纯仿真库。
- 多个模块的默认数值标记为 `DEBUG_ONLY_UNVERIFIED`，只用于方程自检和测试；它们不是经过标定的物理参数，不能直接用于正式实验。
- 使用前请看对应模块的 `VALIDATION.md`。

## License

MIT
