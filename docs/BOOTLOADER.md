# H743分区启动与串口升级

本实现适用于STM32H743IITx的2MiB、未交换bank的内部Flash。
2026-11-04用户要求用独立Bootloader、大APP_A及小APP_B代替历史单APP全片布局。
APP_A当前承载原始GNSS/IMU/物理轮速采集转发，Jetson负责空间融合；不重启历史MCU导航pipeline。
常规升级只擦指定APP槽，不修改Bootloader、另一槽、选项字节、OTP或标定数据。
首次迁移与常规升级不同，不能把链接于APP_A的裸BIN当作旧全片镜像使用。

|区域|起始地址|总大小|可用镜像最大字节|
|---|---|---|---|
|Bootloader|0x08000000|128KiB|131072|
|APP_A|0x08020000|1664KiB|1703904|
|APP_B|0x081c0000|256KiB|262112|

两个槽末尾各32B是最后一次性写入的commit metadata。APP_A覆盖bank1扇区1..7和bank2扇区0..5；
APP_B仅bank2扇区6..7。链接脚本硬限制ROM大小，`SystemInit`从链接符号设置VTOR。
不使用运行时重定位，也不把同一地址的BIN复制到另一槽；必须按目标槽重新链接。

## 开机与返回Bootloader

普通复位后在USART1 PA9/PA10、1Mbps、8N1接收1.5s。
无有效烧写任务时验证APP_A的metadata、完整镜像CRC32C、MSP及Thumb reset vector后启动A。
从APP发起的请求将此窗口延至30s；有效INFO也占用30s准备窗口，方便CLI发送BEGIN。
成功BEGIN之后不自动运行任何APP，断开、失败或半写镜像均留Bootloader供再次维护。
本次选B的烧写流程最后明确RUN B，只运行此次B；其后的普通复位仍默认A，不持久改变启动槽。
不存在自动回滚。APP_A无效时不会以APP_B代替。

APP_A及示例APP_B扩展现有Protobuf协议，只有匹配当前boot nonce的请求才被接纳；
对应ACK的USART1物理TC完成后，写一次性boot request并执行SYSRESETREQ。
不会从业务ISR/当前栈直接跳到boot地址。具体typed请求/ACK见公共proto的BOOT_ENTER_REQ/ACK。
APP_B开发必须持续调用请求服务，不能用外设等待、长临界区或无界循环堵住维护入口，
详见[APP_B开发约束](../AppB/AGENTS.md)。

boot request占用RTC backup registers0..7，register8保存Bootloader消费前的RCC_RSR，
register9为最近启动DWT时钟诊断（0正常，1不可用）。
仅打开RTC APB访问和PWR DBP，不启用RTC、不改变calendar/时钟源、不复位backup domain。
magic、反码、版本及校验完整，且仅SFTRST而非POR/BOR才承认。每次消费都清除请求。
首次SWD软件复位不会读未知SRAM ECC。RCC复位原因先存BKP8再清sticky标志，
避免此前的POR标志永久压住后续软件请求；需要复位诊断时读取BKP8，不能再假设RCC_RSR保留此前原因。

## TIM2失效时的维护入口

APP_A正常串口入口继续使用独立TIM2的DMA防覆写检查。TIM2 unavailable时，
同一USART1消费者和同一COBS parser可进入维护专用分支：用实际SystemCoreClock和
已启用、确实推进的DWT周期数检查DMA poll/copy窗口，1024B/1M8N1采用3/4容量，
即7.68ms；HAL毫秒仅辅助长缺口与500ms ACK TTL，不伪装成TIM2微秒。
首次、模式切换、时钟变化、DWT停止/回绕、DMA歧义或copy不安全均丢弃并重锚，
parser丢弃到零delimiter。配套维护请求前先发送空delimiter以重新建立边界。

该分支只派发CRC和完整当前boot nonce通过的BOOT_ENTER_REQ；probe、coarse seed、
RTCM/relay及其它普通帧均丢弃，不产生任何时钟、UTC或RAW采样资格。
ACK仍需原500ms期限内的匹配物理TC；DWT未就绪或CPU时钟未知时继续fail closed。
`boot_maintenance_rx`保留丢弃/重新同步计数，生产C回归覆盖TIM2失效仍能经合法请求
返回boot、非维护帧无效、DMA/clock/DWT歧义拒绝后恢复；实板故障注入未验证。

## 不完整APP_A的固定失败通知

在尝试默认启动时发现APP_A无效，保持loader接收，并约每秒重复以下24B帧：

```
48 37 42 4c 01 f0 01 0b 00 00 00 00 00 00 00 00 00 00 00 00 bb aa 84 83
```

该帧为opcode0xf0、slotA、status11、seq0、session0、空payload及CRC32C，逐字节固定。
默认镜像校验失败结果缓存，通知周期不会重新计算整槽CRC。
通知按主循环逐byte非阻塞发送，持续接收INFO；完整请求后的ACK先等已开始的通知帧发完，
不交织两帧字节。有效INFO/BEGIN占用会话期间暂停通知。
该通知只表达默认A启动失败，不证明根因是CRC、缺失、ECC或其它特定错误。

## H7BL v1传输协议

Bootloader协议独立于业务Protobuf。所有多字节整数little-endian，最大payload256B。
权威常量位于`Bootloader/boot_protocol.h`，CLI实现位于`tools/h743/h743_boot_cli.py`。
CRC32C使用Castagnoli反射多项式0x82f63b78，初值和末异或均0xffffffff；
`123456789`的CRC为0xe3069283。

20B header格式为`<4sBBBBIHHI`：magic=`H7BL`、version1、opcode、slot(0无/1A/2B)、
status(请求0)、sequence(u32)、payload_length(u16)、reserved(u16=0)、session(u32)。
随后payload及4B CRC32C，校验覆盖header+payload。响应opcode=request|0x80，保留slot/seq，
session为本次健康硬件RNG生成的非零boot会话。没有健康RNG则拒绝维护写入，合格默认A仍可启动。
该会话用于隔离重启残帧，不是密码认证；串口物理访问仍由维护入口控制。

|请求|opcode|payload|作用|
|---|---|---|---|
|INFO|1|空，slot/session0|返回44B `<11I>`：layout1、session、A起始/容量、B起始/容量、chunk最大224、next_sequence、state_flags、selected、offset|
|BEGIN|2|镜像length:u32、CRC32C:u32|只擦选槽；先擦metadata所在最后扇区，再擦其余扇区|
|DATA|3|offset:u32、1..224B data|offset严格连续且32B对齐；除末片外长度为32倍数|
|COMMIT|4|空|读回镜像CRC/vector，最后写32Bmetadata，再读回验证；ACK后仍留loader|
|RUN|5|空|只允许已完整验证的槽；该RUN自身ACK物理TC完成后跳该槽|
|ABORT|6|空，slot0|显式终止当前transfer/fault/run意图；不擦写Flash、不复位或更换session/序号|

INFO不消耗或重置命令序号；新boot从sequence1开始，后续新CLI进程须读取next_sequence，
不能假设仍从1开始。state_flags bit0/1/2依次表示receiving/faulted/pending RUN，
selected为当前目标0/1/2，offset为已接纳字节数。session必须相同。
除了INFO，成功及明确拒绝都消耗当前序号。最近一个完整相同seq/request CRC的请求
只重发缓存ACK，不再擦除或program；同seq不同内容、乱序与其它session拒绝。
BEGIN/DATA/COMMIT/RUN/ABORT的普通响应为空payload。
status值0 OK、1 FRAME、2 SESSION、3 SEQUENCE、4 SLOT、5 LENGTH、6 STATE、7 RANGE、
8 FLASH、9 CRC、10 VECTOR、11 INVALID_IMAGE。

每个DATA帧独立CRC32C，不通过的完整帧不会编程或推进offset/seq。
loader以最多20Hz发送RETRY帧：opcode0xfe/status9/slot当前目标或0、seq=next_sequence、
session当前会话，8B payload `<II>` 为next_sequence及当前offset；该响应本身也校验CRC。
损坏header/未知长度只作有界重新同步，不把其未验证seq当作授权信息。
CLI对CRC RETRY、损坏ACK或ACK丢失最多按`--retries`重发完全相同的原帧（默认3次），
不根据NAK offset跳过数据。相同seq已被接纳时缓存ACK解决重复请求。
FLASH错误、读回错误、整镜像CRC错误均为终态，不能直接重写已program的ECC flash word。
COMMIT ACK丢失可重试；CLI在其后发RUN，RUN ACK丢失可能已启动，需记录结果未知，不能自动重新擦写。

metadata为一个32B Flash word，8个u32：magic0x314d3748、layout1、slot、origin、length、
image CRC32C、~length、前28B的CRC32C。只在镜像读回/vector校验成功后写一次。
末片不足32B补0xff，CRC仅覆盖声明的真实镜像长度。
擦除必须先移除旧metadata所在扇区；不通过重复写0试图使旧ECC word无效。
复位后没有commit的槽、半写数据、错origin/slot和CRC错误均不被运行。
CRC只能检测传输/存储错误，不等于签名或防恶意固件认证。

## 中断任务的显式恢复

CLI退出不会重新启动Bootloader或把seq倒退。重新连接先INFO读取当前next_sequence和任务状态；
默认flash不抢占已存在的selected/receiving/fault任务。调用者必须显式ABORT或使用
`flash --abort-incomplete`，随后新BEGIN先擦目标槽再写。ABORT仅清任务状态，保留Flash内容、
boot session、全局单调序号及最近ACK缓存；重复最新ABORT只返回同ACK，旧ABORT不能取消后来新任务。
已COMMIT镜像可通过新CLI的INFO-next_sequence后RUN，不需重写镜像。

若已处于Bootloader且原生owner恢复持有串口，使用显式`--already-in-boot`维护lease：
同UID IPC只释放串口、不重发APP回跳请求；CLI必须成功验证H7BL INFO再操作。
默认入口仍要求APP匹配ACK再handoff，不以旧APP nonce猜测当前设备状态。
例如B验证失败而A仍健康，可执行：

```sh
python3 tools/h743/h743_boot_cli.py abort --maintenance-socket /absolute/h743-boot.sock --already-in-boot
python3 tools/h743/h743_boot_cli.py run --maintenance-socket /absolute/h743-boot.sock --already-in-boot --slot A
```

ABORT不使半镜像有效，也不把B设为默认。RUN的物理发送超时不允许后来INFO的TC兑现旧意图；
只有同一当前RUN的slot/session/seq/ACK及物理TC都匹配才跳转。其ACK在线路上丢失时仍可能已运行，
这是与本地UART物理TC失败不同的结果边界，CLI不自动擦写来推断执行状态。

## 首次SWD分区安装入口

`tools/h743/h743_flash_factory.py`专用于首次整片迁移，默认只做离线合同校验，
不枚举USB；`--execute`才连接指定probe。它接受`h743-factory-publication-v1`合同，
拒绝旧单APP合同，固定2MiB布局，独立重算A commit且要求B与所有空隙均为0xff。
合同绑定publisher自身、完整MCU生产输入（包含Startup汇编及HAL/CMSIS/USB）、
选定profile/生成头/APP_A构建收据、真实MCU及BOOTADD0、配套host最终ABI和stage依赖。
host安装目录全部文件、原生ELF、生成codec、symlink内容与ABI gate均重新核对哈希。

现场协调者先停止H743串口owner并确认无重复CAN发送者，再生成有效期不超过300s的
`h743-factory-maintenance-guard-v1` guard，绑定本次合同。`can_sender_count`允许0或1；
`single_can_sender_verified=true`表示已核实没有重复发送者，不要求为满足门控启动发送者。
guard还需`root_reviewed`、`localization_interruption_authorized`和
`h743_serial_reader_stopped`均为true，以及观测/到期Unix时间。
设备必须初始RUNNING，连接只用attach，禁止auto-unlock及选项字节修改。

```sh
python3 tools/h743/h743_flash_factory.py --contract /absolute/factory-contract.json --contract-sha256 <SHA256>
# 以下命令越过不可逆擦写边界；须由现场协调者使用本次审核完成的合同执行。
sudo -n python3 tools/h743/h743_flash_factory.py --contract /absolute/factory-contract.json --contract-sha256 <SHA256> --execute --output /absolute/new-journal
```

先持久化TARGET_DIRTY，再经已固定哈希的RAM算法执行一次EraseChip覆盖两个bank，
一次精确factory BIN写入，一次运行复位，随后完整2MiB逐字节读回。
不备份旧Flash、不自动重试擦写/回滚；失败记录阶段故障并交现场协调者保留暂停或未知状态。
成功读回只标`flash_verified`，仍需新鲜APP_A HELLO/build/UID及主机采集、B验证、CRC重传和
返回A的实际收据才能认定上线通过。旧`observe_h743_time_pair.py`单APP合同观察器不能
用于声称新factory合同已完成运行验收。

离线回归不访问设备：

```sh
python3 tools/h743/test_flash_factory.py
python3 tools/h743/test_flash_application.py
```

## 构建、首次安装及常规CLI

从H743工程目录运行：

```sh
make bootloader BUILD=build/slots TOOLBIN=/path/to/arm/bin
make app-a BUILD=build/slots TOOLBIN=/path/to/arm/bin
make app-b BUILD=build/slots TOOLBIN=/path/to/arm/bin
make factory BUILD=build/slots TOOLBIN=/path/to/arm/bin
```

`factory`生成完整2MiB `build/slots/factory.bin`、稀疏`factory.hex`及`factory.json`；
包含Boot、按新地址链接的APP_A与其有效metadata，APP_B保持擦除值。
首次安装必须完整擦除2MiB后核对完整BIN+0xff；稀疏HEX未覆盖APP_B，不能据HEX写入成功推断旧B已擦。
构建本身不操作设备。BIN/ELF/HEX/JSON产物及哈希放build或`.runtime/evidence`，不提交Git。
若从旧单APP迁移，必须使用审核后的完整factory镜像，核对MCU UID、2MiB、RDP/保护、
bank未交换及启动选项，然后按独立SWD维护流程安装/读回/运行验证。
本次源码工作未执行该硬件安装，历史whole-application脚本及其默认origin/ABI不能直接套用新布局。

常规升级先离线检查镜像与目标：

```sh
python3 tools/h743/h743_boot_cli.py plan --slot B --image build/slots/app-b/H743_APP_B.bin
```

通过原生主机的独占维护socket自动请求APP进入Bootloader、释放串口后升级：

```sh
python3 tools/h743/h743_boot_cli.py flash --maintenance-socket /absolute/h743-boot.sock \
  --slot B --image build/slots/app-b/H743_APP_B.bin \
  --image-manifest build/slots/app-b/H743_APP_B.image.json
```

socket来自当前原生节点的boot维护参数，不猜在线路径。维护结束必须释放lease恢复唯一串口owner。
已释放的串口也可用`--device /dev/实际设备 --direct-enter`请求APP进入boot；
若设备已在Bootloader则省略`--direct-enter`。禁止并行开串口抢占原生owner。
CLI默认BEGIN180s、普通5s、COMMIT30s。Flash请求逐帧stop-and-wait，接到ACK才发下一片；
Flash忙期间主机不能提前发送其它片或状态请求。

## 硬件实现与验证边界

ST RM0433的H743双bank为8×128KiB/每bank、256bit Flash word、带ECC。
Bootloader不依赖同bank可读：Flash操作与忙轮询的完整调用链在AXI SRAM的`.RamFunc`中，
关闭中断且使用DWT有界轮询并喂独立看门狗。硬件忙超期后不返回仍忙bank执行，留RAM受控失败，
不自动重试、复位或继续擦写。擦除/编程阻塞只在维护Bootloader中，不进入APP_A原始采集转发循环。

H743双ECC错误产生AXI bus error。受控读函数只用已知汇编单条LDR；只有active probe、
正确APP地址、stacked PC精确等于该指令、仅precise data fault且对应bank DBECC标志成立时，
才返回命名resume并使读操作失败，拒绝该镜像。BFAR可能受ES0392影响，不作错误地址准入依据。
保存SR/ECC_FA/CFSR及计数供SWD诊断；不会跳过任意fault或信任错误读值。
Bootloader自身损坏、非预期fault或硬件仍忙不是可由此保证恢复的情况。

离线回归覆盖生产C协议/CRC、错槽、边界、乱序、重复请求、manifest-first擦除、模拟中断写入、
读失败、校验失败、默认A的1.5s/30s及计时回绕。CLI另有真实生产C core经PTY联调。
ARM构建和反汇编验证向量、槽容量、RAM Flash例程及单条load/resume布局。
Boot及APP_B启动先按Cortex-M7的LAR解锁DWT，检查启用/支持状态，最多1024次
NOP/read确认真实CYCCNT推进，之后才使用周期deadline或依赖它的RNG HAL tick。
APP_B失败立即请求返回Boot；Boot失败拒绝维护写入，若layout正确且APP_A完整仍直接启动A。
此时若A也无效则保持硬件故障状态，无法承诺正常1Hz失败通知，不使用NOP伪造毫秒。
纯C stub覆盖锁住、不支持、计数停止及推进分支；硬件锁状态与真实周期精度仍未实板注错验证。
依据[Arm Cortex-M7 TRM DDI0489F §11.3](https://documentation-service.arm.com/static/5e906dc68259fe2368e2abbe)。

没有进行实板烧录、真实断电、ECC硬件注错、串口电气/看门狗与实车负载验收。
离线成功不等同硬件完整掉电容错或实时最坏时延保证。

一手依据：
[ST RM0433](https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
§4.3/4.7/4.8；[AN5342 Flash ECC](https://www.st.com/content/st_com/en/technical-documents/an5342--how-to-use-error-correction-code-ecc-management-for-internal-memories-protection-on-stm32-mcus-stmicroelectronics_asset/chunk-003-topic-an5342-test-ecc-flash.html)；
[ES0392](https://www.st.com.cn/resource/en/errata_sheet/es0392-stm32h742xig-stm32h743xig-stm32h750xb-stm32h753xi-device-errata-stmicroelectronics.pdf)。
