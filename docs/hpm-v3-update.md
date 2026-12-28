# HPM V3 USB / Classic CAN 升级

GUI 的 USB 页面同时支持旧 gs_can USB v2 和 HPM V3（制品修订3/4）。CAN 已合并为[统一入口](can-update-entry.md)：默认监听心跳并核对完整 1018，选择已知 HPM 后捕获；LSS 只在显式选择型号后的故障恢复模式开放。STM32／Motor 保留各自原生后端。

## 捕获与等待

底盘 IMU（bimu）在 1 Mbit/s Classic CAN 上可直接从应用进入升级。依次点击「发现设备」「选择设备」「连接 IMU Bootloader」。发现和选择阶段只读。连接时，上位机收到所选节点的心跳并复核身份。如果应用仍在运行，上位机会向该节点发送一次 NMT Reset Node（CAN ID 0，数据为 0x81 和所选 Node-ID），期间 IMU 数据会中断。请保持供电。

应用的 `0x1018:03` 为 `0`，V3 Bootloader 为 `0x0200`。复位后上位机会等待该节点新的心跳，再读完整身份。厂商、产品和序列号必须保持一致，且只有确认进入 V3 后才能访问 `0x2110`。已经处于 Bootloader 的设备无需复位。只有手动确认升级后才会写入固件。

完全 OPEN 的 bimu PCB 1.1（硬件版本有效且为 `0x00010001`，支持明文 format4）在捕获后自动获取最新稳定版。上位机使用固定的 `hpm-bimu-v3` 发布配置，从 [stable 清单](https://downloads.hexmeow.com/dfu/v1/releases/6865786d/62696d75/latest.json) 核对来源、产品、长度和 SHA-256。下载后通过原会话重读 GET_INFO，再按设备的硬件范围、安全模式和防回滚下限校验固件。发布版本仅用于展示。OPEN 设备允许无签名明文包，界面会单独标明签名状态。

在线获取失败时可点击「重新获取最新固件」，也可手选兼容的本地 `.hpmota`。其他 V3 设备保留本地文件流程。

USB 或故障恢复模式请先点击等待，再给下位机上电或复位。USB 最长等待 30 秒，只接受唯一匹配的 vendor bulk 设备；连接多台 USB 目标时明确报错。CAN 等目标 `700+Node-ID` 心跳后才发只读探测，不会在无人 ACK 时预先灌入升级帧。适配器须保持正常 ACK，不能设 silent。

正常入口从发现列表选择已有地址的 HPM。故障恢复模式确认 HPM 型号后，填写已有 Node-ID；未配置时勾选 LSS，填写已知 Vendor/Product 和确认空闲的分配 ID（1..127，排除 100/101）；EVK3 Product为`0x45564B33`，底盘IMU bimu为`0x62696D75`，故障恢复须明确选择对应图文卡片，不能互相代用。可填写完整 UID 进一步约束目标。LSS 仅匹配已知 vendor/product/revision，逐位扫描 serial，Configure／Store 后等新地址 boot-up，再进行 SDO INFO／CLAIM。目前一次捕获一个目标；不承诺多节点批量升级。

成功 CLAIM 后设备在 RAM 锁存等待，**不发送周期保活，不会因工具暂停、关闭、断线或长期无报文自动启动 APP**。RELEASE只释放会话owner，接口选择保持至复位；同一接口可重新CLAIM，另一接口不能接管。工具崩溃且 owner 未释放时可以重新上电；上电重新校验 APP／journal，APP 有效且未再次捕获时正常启动。UPDATING／无效 APP 仍留在恢复入口。

GUI 持有捕获所用原生 session／USB interface／CAN lease；选择文件时无需重新捕获。升级前再次读取完整身份，文件 token 仅使用一次，取消或结束后应重新捕获。

## 设备与文件的识别

- 只有精确的旧 `GET_INFO.bl_version == 0x0100` 继续映射为 `gcan`（gs_can）；旧明文 `.bin`、受保护 `.hpmota/2`、在线 R2 profile 与 KN_DATA 流程保留。
- V3的`bl_version==0x0200`从INFO读取实际Product、UID、capabilities、安全模式与布局，不按版本猜产品。
- 兼容旧`hpm-bl-ota/3`（app0.bin完整槽，manifest2000/入口3000）及新`hpm-bl-ota/4`（app.bin tail，manifest物理3000/入口4000）。max_format3/4必须与文件精确匹配，格式4还核对caps bit8和明确布局，擦写前拒绝跨布局。
- 检查ZIP唯一成员/名称/限长、meta、digest、manifest/padding、产品/硬件/ARV、P-256签名和目标公钥指纹；旧3解析及ROM检查保留。格式4的前12 KiB是制造资产，不由升级包修复。
- 格式4加密包携带128 B opaque key_wrap.bin；GUI只核对公开结构/CRC/绑定，设备解封并核对签名覆盖的密钥材料承诺。目标须报告EXIP升级能力且编码匹配；不降级成明文。GUI不持有wrap-key或DEK/nonce，不引用旧 gs_can 或 OPEN bimu 的在线配置。加密 V3 使用本地文件。10-30 Linux单板加密CAN已通过；自动制造量产配方和其他平台仍待验收。

V3 执行 `PREPARE → WRITE → COMMIT → JUMP`；擦写前按安全模式校验完整性、签名要求和兼容范围。WRITE 命令之间可取消，COMMIT／JUMP 等待完整应答。GUI 区分 JUMP ACK 与 APP 健康确认，当前没有通用 APP 健康通道。

## CAN 对象字典与长度

| 对象 | 类型／权限 | 含义 |
| --- | --- | --- |
| `1018:00` | u8 RO | 4 |
| `1018:01..04` | u32 RO | vendor / product / revision / UID-hash serial |
| `2110:00` | u8 RO | 2 |
| `2110:01` | DOMAIN WO | 完整 V3 envelope 请求 |
| `2110:02` | DOMAIN RO | 对应 V3 envelope 应答 |

主机请求 `600+Node-ID`、目标应答 `580+Node-ID`；LSS 使用 `7E5/7E4`。所有升级帧都是 **11 位标准 Classic CAN data frame，最多 8 字节**。不使用 CAN-FD、BRS、扩展帧或 RTR。SocketCAN 链路由系统管理，须预先配置 nominal 1 Mbit/s；物理链路可以容纳其他设备的 FD 报文，但它们不会进入本升级协议。gs_usb 按 Classic 1M 打开。

复用 `canopen-sdo` 的标准 segmented SDO，每个 data segment 最多承载 7 字节；SDO 每步有 timeout，整个 envelope 共用截止时间。ACK 丢失时仅重试完整 envelope／相同 request ID，设备缓存避免重复擦除。上传应答在分配 buffer 前检查 size≤136。目标掉电后的硬件 TX 队列取消仍取决于适配器，不能由软件 timeout 推断已取消硬件重发。

格式4加密的128字节opaque key-wrap走同一 DOMAIN：128 字节本身需要 19 个 SDO 数据 segment；完整 PREPARE（descriptor96 + signature64 + wrap128 + session12 + envelope8）共 308 字节，需要 44 段，另加 initiate／ACK。加密路径已接入，Linux单板已通过OTP强制EXIP/交接、永久密钥保护及真正冷启动；不复用旧版独立WRITE_KN_DATA opcode。

## 验证与平台边界

Linux EVK 实测记录见 bootloader 的 `experiments/validation-v3-latched-gui-2026-10-26.md`。GUI 使用跨平台 nusb、can-transport／canopen-sdo，未进行 macOS／Windows 真机验收；Windows 首次 WinUSB 绑定、macOS 插拔及不同 CAN 适配器仍需原机验证。

Rust 核心回归：`cargo test --offline --manifest-path src-tauri/Cargo.toml -p hpm-usb-dfu`。主程序回归：`cargo test --offline --manifest-path src-tauri/Cargo.toml --lib`。前端：`npm test`、`npx tsc --noEmit`、`npm run build`。

显式实板 helper：`cargo run --manifest-path src-tauri/Cargo.toml -p hpm-usb-dfu --example v3_usb -- signed.hpmota 35`，先等待再启动目标，静默 35 秒后写入签名 APP。CAN 对应 ignored test 需明确设置 `HPM_V3_LIVE_CAN`、`HPM_V3_LIVE_ARTIFACT`；它会写入 APP，不能混入默认测试。

## 当前捕获和交接策略

USB完整合法PING/INFO/STATUS或成功CLAIM即选定USB；枚举/半包/无效命令不算。CAN的LSS/1018/INFO仅发现，成功SDO CLAIM才选定CAN，另一接口返回BUSY。CLAIM后无自动退出，RELEASE不跨接口接管。BL整个服务期间保持EXIP可配置，最终清理并在跳APP前锁；JUMP直接交接，不强制额外复位。新完整请求会取消尚未发送完应答的旧JUMP/REBOOT。

Linux IMU已通过format4明文Classic CAN全量升级、首扇区中断恢复、旧schema/坏签名拒绝、延迟JUMP取消、无额外复位及真实APP健康确认。10-30新IMU已通过完整加密交接与冷启动；新格式USB/双接口实板、多设备及macOS/Windows仍待验收；早期EVK USB记录不能替代新布局结果。

2026-10-30：`hpm_v3_can`同一Rust后端在Linux通过新2号IMU的format4加密完整升级，显式绑定bimu产品和完整UID、静默等待10秒后COMMIT/JUMP；独立UART观测APP EXIP guard与健康CONFIRMED。此项调用忽略的live硬件测试，未运行完整Tauri交互，也不是macOS/Windows结果。测试可用`HPM_V3_LIVE_PRODUCT`和`HPM_V3_LIVE_UID`指定已知目标，默认仍为EVK；只在明确选择已授权实板时运行。
