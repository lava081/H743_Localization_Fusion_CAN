# H743 车辆 GNSS / IMU / 轮速融合定位

GPS 解码、轮速选择、航向融合、ENU 预测、失锁 DR、异常恢复和质量判断均在 H743 内完成。主机接收 20Hz 业务帧及低频诊断，不重复进行融合积分。

- [需求与验收基线](docs/INS_REQUIREMENTS.md)
- [文本协议与调试接口](docs/PROTOCOL.md)
- [双天线当前诊断](docs/DUAL_ANTENNA_DIAGNOSIS.md)
- [修复与验证记录](docs/VALIDATION.md)

停车启动时双天线暂不可用，先输出 IMU provisional 航向；可靠双天线或稳定行驶 course 可改善对准。已有估计值在质量下降时保留，独立标志和诊断报告是否当前可用、是否绝对定位、是否超出 DR 质量预算。全部输出数值齐全不等同于已验证定位精度。

## 构建与离线回归

需要 ARM GCC/newlib 与 GNU make。可通过 PATH 使用 arm-none-eabi 工具链，或指定 TOOLBIN。正式版和调试版使用独立构建目录：

```
make TOOLBIN=/path/to/toolchain/bin BUILD=build/firmware
make TOOLBIN=/path/to/toolchain/bin BUILD=build/firmware-debug EXTRA_DEFS=-DFUSION_FAULT_INJECTION_ENABLE=1
make test BUILD=build/validation
make test-sanitize BUILD=build/validation
```

仓库不包含 `Drivers/STM32H7xx_HAL_Driver/`。从与本工程兼容的 STM32CubeH7 版本补齐该目录的 `Inc/` 和 `Src/` 后才能重新编译。

Jetson-9 快照仅保留 `build_gnss_static_stability/firmware/` 中可直接用于烧录的 BIN、HEX、ELF；对象文件、映射文件和主机测试构建产物不纳入仓库。

离线测试需要 CMake 和主机 C 编译器，直接编译实际生产 C 模块，硬件采集由有限 mock 替代。包含 GNSS/IMU 真实字节帧到融合/文本的串联回放，不依赖 ROS、串口、实车或在线编译。

主机协议兼容检查可显式指定相邻主项目：

```
python3 tests/test_host_contract.py --replay build/validation/host/test_navigation_replay --host-repository /path/to/yinxicar-tree-support
```

仅调试固件包含带 60 秒最大租期的 SWD GNSS 屏蔽邮箱；正式固件不存在该可写符号。使用方式见协议文档。默认禁用不参与融合的第二路 IMU 软串口，以避免约十万次/秒的潜在定时中断；启用前需实测采样抖动与 MCU 负载。

## 部署与回滚

烧录前保留板上完整 Flash 备份、设备 UID、镜像 SHA256 与源代码快照。车辆须物理静止、驱动禁用，当前功能允许定位中断。当前环境已具备 pyocd，但该版本没有 `verify` 子命令；使用 `tools/verify_firmware.py` 读回比对 BIN。BIN 的空洞使用 0xff，与 HEX 擦除后保持一致。

被动串口采集用 `tools/capture_serial.py`，同一端口只能有一个读取者；不要与 ROS 接收器并用。`tools/analyze_capture.py` 分析原始帧和接收时间。`tools/probe_gnss.py` 只轮询 GNSS USB 配置与状态，不写配置。工具不启动或重启整车控制服务，不发送动作。

当前算法未实现经过标定的完整捷联惯导/EKF、IMU 零偏温漂估计、垂向 DR、可信融合协方差或轮径/外参自动标定。位置精度、方向安装正负和代表性整车负载时序应以现场证据验收。
