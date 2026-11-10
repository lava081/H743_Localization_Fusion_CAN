`h743_app_b::run` supplies a temporary APP_B with a 1Hz HELLO and continuously
available Protobuf BootEnter service on USART1 PB14 TX / PB15 RX (AF4) at
460800 8N1, matching Boot and APP_A. Use its bounded
experiment hook for a small validation or one-time peripheral configuration.
Keep the outer loop after the experiment succeeds, fails, or finishes.

RX and TX progress independently with fixed buffers. A hook exceeding 50us is
paused; the maintenance service continues. BootEnter accepts one fresh nonce
bound to the current boot ID and transaction ID, ACKs it once, and resets through
the RTC backup marker only after the complete matching ACK reaches physical TC.
A normal reset returns through Boot to A. Initialization failure or panic resets
to Boot maintenance. The implementation allocates no heap.

APP_B HELLO `init_status` retains the maintenance template's cumulative flags:
bit 0 reports a UART RX error, bit 1 a maintenance-loop service gap over 100us,
and bit 2 a hook paused after exceeding 50us. These flags remain set until reset;
they are not the APP_A collector's initialization result. An empty experiment
hook does not guarantee that all encoding and maintenance work fits the RX gap.

See `AGENTS.md` in this directory before adding experiments. Build with
explicit selected-profile `WHEEL_PROFILE` and `WHEEL_PROFILE_SHA256` environment
variables and `../cargo.sh build -p h743-app-b --features firmware --release`; the shared
linker selects `0x081c0000` and excludes the final 32-byte manifest. Supply the
raw image to the existing host CLI; only Boot commits the manifest.

## 版本控制边界

本目录默认忽略，`.gitignore` 仅反忽略维护基础设施：`AGENTS.md`、`Cargo.toml`、
`build.rs`、本文及 `src/lib.rs`、`src/main.rs`。普通固件保持通用维护循环，空 hook
返回 `None`；传感器端口由平台唯一持有，不执行探测、配置或协议实验。

实验源和其入口、feature、清单、锁文件保留在本目录本地，不纳入 Git，也不强制添加。
本地实验可使用被忽略的 `experiments/Cargo.toml` 独立 crate，依赖这里的维护库，
并由同一 `h743_app_b::run` 调用有界 hook；不要把实验模块导入已跟踪的维护库。
独立清单必须保留固定工具链、HAL 补丁和 release/linker 配置，使用 APP_B 槽布局，
排除最后 32 字节；不能因独立清单而退回未修正的上游 HAL。

从 `rust/` 目录通过 `./cargo.sh build --manifest-path app_b/experiments/Cargo.toml`
构建本地实验，追加其本地 feature 和 release 参数。构建、候选和证据仍输出到根
`.runtime/`，实验源码留在 `app_b`；不要写入归档目录。
实验结束、失败或无外设响应时始终保留 Boot 回程，并按授权恢复普通维护版本及 APP_A。
具体实验源码不作为通用框架的一部分提交，配置规范和真实验收结论可以独立记录。
