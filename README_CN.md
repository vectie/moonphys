# MoonPhys

[English](README.md) | [产品契约](docs/PRODUCT_CONTRACT.md)

`vectie/moonphys@0.2.0` 是独立的 MoonBit 物理计算模块，涵盖刚体积分、碰撞接触、铰链运动学、关节控制、高度场世界、支撑评估与强类型物理审查记录。该模块从 MoonMoon 的 `src/moonphys` 拆出，物理算法与 JSON 字段保持原样。源码仓库位于 [vectie/moonphys](https://github.com/vectie/moonphys)，源码发布与 Mooncakes 注册表发版相互独立。

[articulation 子包](articulation/README.md) 补充了耦合浮动基动力学、铰链电机、凸网格接触与确定性 CPU 单步求解，原有根包与 review 接口继续可用。

主包通过 `vectie/moonphys` 导入，模型元数据审查子包通过 `vectie/moonphys/review` 导入。原先依赖 `vectie/moonmoon/src/moonphys` 及其 `review` 子包的代码，可通过 MoonMoon 生成的转发门面继续编译。经由门面访问枚举构造器时，短包限定写法需改为带类型名的形式，兼容性细则见 [MIGRATION.md](MIGRATION.md)。

```moonbit
import {
  "vectie/moonphys" @physics,
}
```

本模块唯一的外部依赖是 `vectie/moonnum@0.1.0`。`Vec3`、`Basis3` 和 `Transform3` 及其函数与方法归属公共包 `vectie/moonnum/geometry`，并在本模块重新导出。物理状态、接触、约束、世界模型与评估类型归属 MoonPhys。模块依赖方向固定为 `MoonMoon -> MoonPhys -> MoonNum`。MoonPhys 与 MoonNum 均不依赖 MoonMoon、MoonRobo、界面层、机器人 SDK、MuJoCo、Python 或 LibTorch。

数值模型维持原有边界，定位为显式可移植的物理模型与审查计算，并非 MuJoCo 或硬件 SDK 的替代品。拆分过程没有向 MoonPhys 引入训练流程、自动微分、张量算子或外部仿真器接口。

本地 `moon.work` 文件同时挂载本模块与同级目录 `../moonnum`，MoonMoon 的工作区则一并包含 MoonMoon 自身。同级检出就位后，运行 `moon check --target all` 可检查生产代码与迁移测试的类型正确性而不执行测试，运行 `moon info` 可生成公共接口，运行 `moon fmt` 可格式化源码。

2026 年 11 月 19 日的原生工作区测试结果为 **127 项通过，0 项失败**，涵盖共享 MoonNum 套件并显式选用 Accelerate BLAS 后端。既有编译器废弃警告仍保留。该结果属于可移植数值验证，并非硬件或外部仿真器认证。源码映射、兼容契约、验证记录与不可变原始源码快照详见 [MIGRATION.md](MIGRATION.md)。本仓库沿用 MoonMoon 的 [Apache-2.0](LICENSE) 许可证。
