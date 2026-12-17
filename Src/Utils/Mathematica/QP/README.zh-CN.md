# QP / TinyMPC

## 概览

本模块封装 [TinyMPC](https://github.com/TinyMPC/TinyMPC)，实际依赖来自
[SCNU-PIONEER/IntegralTinyMPC 的 pinycore 分支](https://github.com/SCNU-PIONEER/IntegralTinyMPC/tree/pinycore)，
固定提交为 `c06fe37001128a787f17ba67d496d44e6d485b67`，不使用 `Intergal` 分支。

- 依赖源码已修复 `rho·I` 重复累加：Q、R 保存原始阶段权重，预计算时只增加一次 ADMM 惩罚。
  PinyCore 不再修改 `tiny_api.cpp` 的数值实现。
- 固件和主机测试直接编译固定提交中的 `tiny_api.cpp`、`admm.cpp` 等上游源码；本地不生成或替换数值源码，也不改变日志行为。
- 构建统一使用框架自带的 `Lib/Eigen3`，上游捆绑的 `include/Eigen` 不进入编译单元。

CMake 校验 TinyMPC 检出必须精确匹配上述提交，不匹配时配置会报错。仓库的 `ThirdParty/` 不纳入版本控制，因此干净克隆或 CI 必须在配置前拉取指定 fork 和提交；已有旧版检出可执行以下命令迁移（先确认第三方工作区没有未提交修改）：

```bash
git -C ThirdParty/TinyMPC remote set-url origin https://github.com/SCNU-PIONEER/IntegralTinyMPC.git
git -C ThirdParty/TinyMPC fetch origin pinycore
git -C ThirdParty/TinyMPC switch --detach c06fe37001128a787f17ba67d496d44e6d485b67
```

上层代码只使用框架的 `Matrix`，不直接接触 Eigen，关系类似 HAL 库之于标准库/寄存器。同步求解接口由 `TinyMPC.hpp` 提供；异步 FreeRTOS 适配器位于 APP 层 `MPCTask.hpp`，其生命周期、队列和结果处理规则见 [MPC 异步任务 README](../../../App/MPC/README.zh-CN.md)。

```text
业务代码 ──> TinyMPC<nx, nu, N>（Matrix 接口，TinyMPC.hpp）
              └─> TinyMpcBackend（float 数组接口，TinyMpcBackend.hpp/.cpp）
                    └─> 上游 TinyMPC（Eigen，double，ThirdParty/TinyMPC）
```

Eigen 和上游头文件只在 `TinyMpcBackend.cpp` 中包含。上游头文件在全局写了 `using namespace Eigen`，
如果暴露到业务代码中会与框架的 `Matrix` 重名冲突。

## 求解问题

```text
min  Σ 1/2 (x_k - xr)' Q (x_k - xr) + 1/2 (u_k - ur)' R (u_k - ur)
s.t. x_{k+1} = A x_k + B u_k + f
     xMin <= x_k <= xMax
     uMin <= u_k <= uMax
```

`N` 表示 N 个状态节点和 N−1 个控制量。阶段代价适用于非终端节点；
终端处理沿用上游稳态 Riccati 缓存，不是简单地把终端权重设为 Q。

## 启用

在 menuconfig 中打开 `utils config -> mathematica config -> QP (TinyMPC)`（`USE_MATHEMATICA_QP`），
会自动打开 `USE_MATHEMATICA_MATRIX`。打开后 `utils` 会私有链接上游的 `tinympcstatic`；
未打开时不会下载或编译 TinyMPC 与 Eigen。

## 使用示例

本模块只做数学运算，不创建任务、不涉及调度。与 `LQR`、`KF` 一样，直接作为 APP 层类
（如底盘 `Mecanum`）的成员构造，在该类已有的任务/控制周期中调用 `solve()` 即可。
每个实例拥有独立的求解器，多个模块可以各自持有自己的 `TinyMPC`。

```c++
#include "TinyMPC.hpp"

// Construct after HAL initialization: 2 states, 1 input, 10 state nodes.
class Planner final {
public:
    Planner()
    {
        ready_ = mpc_.ready() &&
                 mpc_.setBounds({ { -5 }, { -5 } }, { { 5 }, { 5 } }, { { -2 } }, { { 2 } }) &&
                 mpc_.setStateRef({ { 0 }, { 0 } });
    }

    // On failure, preserve _u and let the caller choose its fallback controller.
    bool step(const Matrix<2, 1> &_x, float &_u)
    {
        if (!ready_ || !mpc_.setInitialState(_x) || !mpc_.solve())
            return false;
        Matrix<1, 1> input;
        if (!mpc_.getInput(input))
            return false;
        _u = input(0, 0);
        return true;
    }

private:
    TinyMPC<2, 1, 10> mpc_{ { { 1, 0.1f }, { 0, 1 } }, // A
                            { { 0.005f }, { 0.1f } },  // B
                            { { 10, 0 }, { 0, 1 } },   // Q
                            { { 0.1f } },              // R
                            1.f };                     // rho
    bool ready_ = false;
};
```

## 接口

| 接口                                      | 说明                                            |
| ----------------------------------------- | ----------------------------------------------- |
| 构造函数 `(A, B, Q, R, rho, f, settings)` | 创建求解器并预计算 Riccati 缓存                 |
| `ready()`                                 | 构造时求解器是否初始化成功                      |
| `setSettings(settings)`                   | 校验并更新设置；成功返回 `true`，失败保留原配置 |
| `setBounds(xMin, xMax, uMin, uMax)`       | 设置上下限，未调用前视为无约束                  |
| `setInitialState(x0)`                     | 设置当前状态                                    |
| `setStateRef(xRef)` / `setInputRef(uRef)` | 设置参考值                                      |
| `solve()`                                 | 求解，收敛返回 `true`                           |
| `getInput(u, k=0)` / `getState(x, k)`     | 检查索引并读取；失败返回 `false`，保持输出不变  |
| `input(k=0)` / `state(k)`                 | 兼容便捷读取；未初始化或索引非法时返回零        |
| `iterations()`                            | 上一次求解的迭代次数                            |

`input/getInput` 的有效索引是 `0…N−2`，`state/getState` 是 `0…N−1`。
读取接口只检查初始化和索引，不表示最近一次求解已收敛；下发控制量前必须检查 `solve()` 返回值。
达到迭代上限时 `solve()` 返回 `false`，候选序列仅供诊断，由业务层决定备用控制策略；
收敛但结果非有限时同样返回 `false`。

设置要求：`maxIter`、`checkTermination` 大于零，两个容差为正且有限，`rho` 为正且有限。
`Q`、`R` 只使用对角线，且 `Q_ii + rho`、`R_ii + rho` 必须为正（Riccati 预计算需要可逆）。
模型、状态、参考值、边界必须有限，边界逐元素满足下限不大于上限（允许相等）。
非法构造参数使 `ready()` 为 `false`；非法设置、边界和参考值不会覆盖已有有效数据。

## 注意事项

1. `Q`、`R` 只有对角线生效，这是上游的行为。
2. 上下限和参考值在整个预测窗口内共用同一组；需要逐步变化的轨迹时要扩展 `TinyMpcBackend`。
3. 未封装上游的锥约束（SOC）、一般线性约束、时变约束、自适应 rho 和代码生成。
4. 构造时会在堆上（`new` -> `pvPortMalloc`）分配上游求解器，上游没有释放接口，
   实例应与所属 APP 对象同生命周期；对象禁止拷贝。
5. 上游的 `tinytype` 是 `double`。H723 的 FPU 支持双精度，F407 只支持单精度，F407 上会明显变慢；
   上板后建议用 `Dwt` 测一次 `solve()` 的耗时，再确定预测步数和 `maxIter`。
6. Eigen 动态矩阵通过 newlib 的 `malloc` 分配，不走 FreeRTOS 堆。`setInitialState()` 类型转换和
   `solve()` 内部临时矩阵也会在控制周期中分配内存；本封装不保证运行期零分配。
   需确认 newlib 堆容量、并发分配保护和任务栈，测量长期运行内存峰值与最坏求解时间。
7. 上游会通过 `std::cout` 输出收敛与错误诊断信息；直接使用云端源码后保留其原始日志行为，需在目标固件上核对 iostream 依赖与映像占用。
8. 本次数值修正会改变控制量和收敛速度，升级后应重新检查约束、调参和周期预算。

## 测试

`test/utils/test_tinympc.cpp` 在主机上将本封装与直接调用上游 API 的结果对比
（第一步控制量误差 < 1e-4，迭代次数一致）。测试还覆盖闭环逐次收敛、非法设置与边界、
非有限值、索引边界、未初始化读取、迭代耗尽、日志开关，以及不依赖上游参考的标量解析解。
解析用例使用 `A=0, B=1, Q=1, R=3, N=3, uRef=1`，验证不同 rho 下首步输入均为 `3/4`。

```bash
cmake -S test -B build/test -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
ninja -C build/test
./build/test/pinyTest "[tinympc]"
ctest --test-dir build/test --output-on-failure
```

## 验证范围

历史验证记录：STM32F407IGHx Debug 配置曾通过 ARM 编译及强制保留封装入口的独立链接检查，
确认 `tiny_solve` 和初始化路径进入 ELF。当时记录的 Debug 静态占用为 RAM 84,184 B、Flash 961,500 B
（1 MiB Flash 的 91.70%）。这些数据对应当时的配置、提交与工具链，不是所有当前构建的占用保证；升级依赖或编译器后应重新测量。

同一历史构建中，QP 相关四个编译单元的 Flash 占用（`arm-none-eabi-size`，未链接裁剪）：

| 配置           | .text 合计 | 说明                      |
| -------------- | ---------- | ------------------------- |
| Debug（-O0）   | 802,071 B  | 占 Debug 全量固件的约 83% |
| Release（-O3） | 117,158 B  | 缩小约 85%                |

该差值仅供历史版本间的代码体积比较，不应用于推算当前全量固件映像。实际应用需按目标配置测量
链接后 Flash/RAM、运行期堆峰值、最坏求解时间和长期运行表现，并验证求解失败时的控制切换。

## 后续方向

TinyMPC 使用 ADMM 求解凸二次规划，并利用 Riccati 递推处理其子问题。未来可将 QP、ADMM 与 Riccati 等通用数学模块拆分复用，再实现框架自有的 MPC 组合层；
