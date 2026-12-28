# MANTA 板端目录与迁移

当前 Jetson 使用部署账户的主目录。`~/MANTA-Jetson` 指向 `~/Pixhawk_RK3588`，仓库内 `jetson_control_system` 指向 `rk3588_control_system`。从两个入口修改的是同一份代码。部署新板时要核对服务中的工作目录、虚拟环境和本机配置，参见[快速检查](rk3588_control_system/QUICKSTART_CN.md)。

下方保留 LubanCat 迁移时的旧账户和地址，仅供历史追溯。

<details>
<summary>旧 RK3588 迁移记录</summary>

# Manta 新板迁移说明

当前开发和运行入口已经统一到 root 用户：

- SSH/VSCode Remote：`manta`
- 板端工程目录：`/root/Pixhawk_RK3588`
- 控制台入口：`http://192.168.137.222:3000`
- 对外保留端口：`22`、`3000`

旧的 `cat` 用户不再作为开发入口使用。`/home/cat/manta_backups` 里保留的是迁移前的工程快照，仅用于追溯；当前运行脚本、服务和 VSCode 配置都应以 `/root/Pixhawk_RK3588` 为准。

如需清理旧用户，建议先确认 `/home/cat/manta_backups` 不再需要，再单独归档或删除。

</details>
