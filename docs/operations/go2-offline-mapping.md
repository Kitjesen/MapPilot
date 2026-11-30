# Go2 / Orin NX 连接与现场交接说明

**Status:** Current Go2 expansion-compute connection and field handoff reference  
**Target:** `unitree/go2` (`env=real`, NVIDIA Orin NX Developer Kit `aarch64`)

物理几何、网卡与传感器外参见 [`config/robots/unitree/go2/robot.yaml`](../../config/robots/unitree/go2/robot.yaml)，日常建图/导航与安全停机流程见 [`docs/operations.md`](../operations.md)。

## 1. 网络拓扑与地址

| 节点 / 接口 | 地址 | 用途 |
| --- | --- | --- |
| Orin NX Wi-Fi (`wlan0`) | `192.168.66.47`（DHCP，历史曾分配 `.65`） | 局域网直连 SSH 与免登录 Web 入口（无需再经旧 Sunrise 跳板） |
| Orin NX 机内有线 (`eth0`) | `192.168.123.18/24` | Go2 SDK2 网卡、MID-360 主机侧地址及无 Wi-Fi 时网线直连入口（无默认网关，`never-default=yes`） |
| Go2 运动主控探测 | `192.168.123.161` | `driver.probe_ip` 有线连通性检查目标 |
| 外接 Livox MID-360 / MID-360S | `192.168.123.20` | 点云与内置 IMU 数据源（新装 MID-360S 出厂为 `192.168.1.1xx`，需设为 `.123.20`） |
| Web 控制台（免登录） | `http://192.168.66.47:5050/` 或 `http://192.168.123.18:5050/` | 现场建图、加载地图、导航、遥控接管与急停（只读观察加 `?observe=1`） |

## 2. SSH 登录方式

SSH 私钥保存在开发电脑本机 `~/.ssh/inovxio_deploy`，明文登录密码与 `sudo` 密码不入库。

### 局域网 Wi-Fi 直连（推荐）

```powershell
ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 -o IdentitiesOnly=yes -o ConnectTimeout=5 -i "$env:USERPROFILE/.ssh/inovxio_deploy" unitree@192.168.66.47
```

### 网线直连（现场无局域网 Wi-Fi 时）

1. 操作电脑有线网卡配置静态 IPv4 `192.168.123.100/24`，网关与 DNS 留空。
2. 登录或启动建图可使用 [`scripts/deploy/windows/start_go2_mapping.ps1`](../../scripts/deploy/windows/start_go2_mapping.ps1)：

```powershell
ssh -t -i "$env:USERPROFILE/.ssh/inovxio_deploy" unitree@192.168.123.18
```

## 3. 生命周期与提权约束

- 现场模式切换与停机统一通过 `ProductControl`（`/opt/lingtu/current/scripts/lingtu` 或 Web 控制台），不要单独手动启停某个 `lt-*.service`。
- 若 `unitree` 账户执行 `install_nav.sh` 或 `ProductControl` 需要 `sudo` 密码，使用交互终端（`ssh -t ...`）输入该台 NX 交付凭据。
- 安装、切换版本或清理历史发布前，保持机器狗静止并确认无正在写入的建图保存任务；切勿删除当前活动地图、`/opt/lingtu/config`、`/etc/lingtu` 或 `/var/lib/lingtu` 下的有效数据。
