# MPC 异步求解任务

`MPCTask.hpp` 为 APP 层提供 TinyMPC 的 FreeRTOS 异步任务适配器。它适用于控制周期不能同步等待 `solve()` 的场景：控制任务提交最新状态和参考量，MPC 任务独立求解，控制任务再非阻塞读取结果。该适配器不定义具体机构模型、提交周期、结果有效期或失败后的执行器策略。

如果现有任务可以承受同步求解延迟，直接使用 `TinyMPC` 通常更简单。求解问题、依赖版本、配置、数值约束和同步接口说明见 [QP / TinyMPC 文档](../../Utils/Mathematica/QP/README.zh-CN.md)。

## 依赖与启用

在配置中启用 `USE_MATHEMATICA` 和 `USE_MATHEMATICA_QP`，后者依赖矩阵模块与 TinyMPC 上游依赖。`MPCTask.hpp` 位于 APP 层，具体 APP 决定何时创建任务、如何组织状态和参考量，以及何时接受求解输出。

当前底盘接入示例见 [Swerve MPC](../RobotModules/Chassis/Actuators/Swerve/README.zh-CN.md)；其交互式 MuJoCo 验证步骤见 [MuJoCo 仿真说明](../../../tools/mujoco/README.zh-CN.md)。

## 模板与生命周期

```cpp
MPCTask<nx, nu, horizon, stackWords>
```

- `nx`：状态维数。
- `nu`：控制输入维数。
- `horizon`：预测状态节点数；输入节点数为 `horizon - 1`。
- `stackWords`：FreeRTOS 任务栈的 `StackType_t` 字数，不是字节数，且不得小于 `configMINIMAL_STACK_SIZE`。

对象必须在 HAL 初始化后构造，并在调用 `start()` 后保持存活至应用结束。该类不可复制；不要在栈上创建短生命周期实例，也不要在启动后销毁对象。构造过程会创建并预计算 TinyMPC 求解器。

初始化应在单一上下文中按以下顺序完成，再将实例交给 APP 的其他任务使用：

1. 构造对象，传入离散模型 `A`、`B`、代价矩阵 `Q`、`R`、惩罚参数 `rho`，以及可选仿射项 `f` 和求解设置。
2. `MPCTask` 不单独暴露 `ready()`；求解器初始化有效性由 `start()` 检查，并通过其返回值报告。
3. 如需约束，在启动前调用 `setBounds(xMin, xMax, uMin, uMax)` 并检查返回值。未设置时求解器按无约束处理。启动后不能再修改边界。
4. 调用 `start()` 并检查返回值。默认优先级为 `TaskPriority_e::LOW1`；允许的优先级范围是 `LOW1` 到 `HIGH1` 之前，并且必须小于 `configMAX_PRIORITIES`。

`start()` 只能成功一次。内部请求队列、结果队列和任务栈使用静态 FreeRTOS 存储，不代表 TinyMPC 求解路径没有堆分配。

## 请求与结果

`Request_s` 包含当前状态 `x`、状态参考 `xRef`、输入参考 `uRef` 及样本标记 `sample`。三个数组分别有 `nx`、`nx`、`nu` 个 `float`。参考量可以非零。`Sample_s` 的字段由所属 APP 定义语义：

| 字段       | 用途                                         |
| ---------- | -------------------------------------------- |
| `tick`     | 采集状态时的 FreeRTOS tick，用于计算样本年龄 |
| `sequence` | 请求序号，用于关联或诊断请求与结果           |
| `epoch`    | 控制模式/状态代号，用于屏蔽切换前的旧结果    |

典型控制周期如下。示例中的维数、边界、模型和栈大小需按具体机构替换；生命周期所有者应确保 `mpc` 在应用运行期间有效。

```cpp
using ChassisMpc = MPCTask<NX, NU, HORIZON, MPC_STACK_WORDS>;

// Construct after HAL initialization and keep the instance alive.
ChassisMpc mpc(A, B, Q, R, rho);
const bool boundsReady = mpc.setBounds(xMin, xMax, uMin, uMax);
const bool taskStarted = boundsReady && mpc.start();

// In the owning APP task, submit a sample without waiting for the solve.
ChassisMpc::Request_s request{
    .x = measuredState,
    .xRef = desiredState,
    .uRef = desiredInput,
    .sample = { .tick = xTaskGetTickCount(), .sequence = sequence, .epoch = epoch },
};
const bool submitted = taskStarted && mpc.submit(request);

// In the control callback, read at most one latest unread result without blocking.
ChassisMpc::Result_s result;
if (mpc.tryRead(result) && result.status == ChassisMpc::Status_e::SUCCESS) {
    // Validate epoch, sample age, and application-specific output constraints before use.
}
```

`submit()` 和 `tryRead()` 要在任务已成功启动后调用。`submit()` 仅适用于任务上下文，不适用于 ISR。一个实例只服务一个 APP 请求方。请求队列长度为 1，`xQueueOverwrite()` 会覆盖尚未开始的请求，但不会中断正在执行的求解；若提交速度持续高于求解速度，中间请求会被跳过。

结果队列同样长度为 1，未读取的旧结果可能被新完成的结果覆盖。`tryRead()` 不等待，并且读到消息不代表求解成功；必须检查状态：

| 状态               | 含义                                                        |
| ------------------ | ----------------------------------------------------------- |
| `SUCCESS`          | 求解收敛且首步控制量为有限 `float`，`u` 可供 APP 进一步验证 |
| `REQUEST_REJECTED` | 状态或参考量未被求解器接受                                  |
| `SOLVE_FAILED`     | 求解器未收敛或求解失败                                      |
| `INVALID_OUTPUT`   | 无法读取控制量，或转为 `float` 后出现非有限值               |
| `NO_RESULT`        | `Result_s` 默认状态；不是任务发出的求解完成状态             |

每个结果携带原请求的 `sample`。APP 应只接受当前模式 `epoch` 的结果，并按自身控制周期和风险要求限制样本年龄。可用无符号 tick 差处理一次 tick 回绕：`static_cast<TickType_t>(now - result.sample.tick)`。`sequence` 可供诊断或关联使用；不要只因有更新请求正在排队，就丢弃仍满足新鲜度和模式检查的结果。

没有新结果时，APP 可按设计继续使用上一份仍有效的控制量。启动后尚无有效结果、结果过期、模式切换、提交失败或求解失败时，应采用该机构明确设计的回退控制；不能把失败结果中的 `u` 当作新控制量。对于安全相关输出，还应自行执行限幅、有限值和设备状态检查。

## 实时性与资源

- `elapsedTicks` 是求解任务开始处理请求到完成之间经过的 tick，包含调度抢占，不包含排队等待。它可用于测量执行耗时，不用于判断输入样本是否新鲜。
- 求解任务空闲时阻塞等待请求。高频提交不会阻塞等待结果的 APP，但可能导致较早请求被覆盖或结果队列中的未读项被替换。该机制不保证固定求解周期或严格的端到端截止时间。
- `stackWords` 应通过目标板实测配置，并检查任务栈余量。TinyMPC/Eigen 路径可能使用 newlib 堆进行运行期分配；部署前要确认堆容量、分配并发保护和长期运行峰值。
- 根据实际维数、预测长度和 MCU 测量最坏求解时间、输入采样到输出采用的延迟、控制任务抖动及求解失败频率。必要时调整预测长度、求解器设置或控制周期。
- 任务优先级需低于 `HIGH1`，默认 `LOW1`。不要通过提高优先级掩盖超预算的求解时间。

## 测试与验证

QP 封装的主机测试、目标编译与资源验证范围见 [QP README 的测试和验证章节](../../Utils/Mathematica/QP/README.zh-CN.md#测试)。机构层还应覆盖以下行为：

- 请求覆盖以及求解进行中提交新请求；
- 结果状态失败、结果队列覆盖、无新结果时保持上一有效输出；
- epoch 切换、样本过期及 tick 回绕；
- MPC 尚未启动、提交失败、首个有效结果尚未产生时的回退；
- 目标板栈余量、堆峰值、最坏求解时间与控制周期抖动。
