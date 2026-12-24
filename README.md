# kernel

V168 的内核仓库：只放内核，不放文档、脚本或打包产物。

V168 的 SoC 是 **MediaTek MT6737T**（4×Cortex-A53，ARMv8-A，**64 位**）。原机 Android 6 是 32 位用户态、原厂内核是 32 位 zImage（`kernel_addr=0x40008000`、`bootopt` 第三段 `32N2`）。

本项目主线内核按 **arm64** 构建。启动路线（2026-12-19 定）：**原厂 LK 不改**——LK 永远按 32 位协议跳 `kernel_addr`，所以 boot.img 的 kernel 段放 **zimage64 shim**（32 位入口，`kernel_addr=0x40200000`；`smc 0x82000200` 切 AArch64 后解压并跳 64 位内核），cmdline 与 initramfs 位置走 DTB 的 `/chosen`。见 v168-ci `docs/7-不改LK启动Linux移植指南.md` 与 `zimage64/`（CI：v168-ci `.github/workflows/build.yml`、`build-7.3.9.yml`）。更早的「改 bootopt 走 LK K64 路径 / 补丁 LK / 重建 LK_64」路线已弃用，过程见 v168-ci `docs/1-lk-boot-64bit.md`。

## 职责

- 提供能在 V168（MediaTek MT6737T，arm64）上启动的主线 Linux 内核。
- 每个待移植的上游版本对应一条分支：`v168-<上游版本>`，例如 `v168-7.3.9`。
- 分支起点 = 该版本上游 Linux 源码的首次上传，V168 的适配（设备树、驱动补丁、内核配置）叠加在其上。
- **基线提交必须是纯上游**（与 kernel.org 原包逐文件一致），任何非上游的文件都要放在基线之后的单独提交里。原因见下面的「换版本」一节。
- 主线没有的 MT6735 / MT6328 支持（`mt6735.dtsi`、`mt6328.dtsi`、`pinctrl-mt6735`、`mt6328-regulator`、mmsys 时钟、`mtk-pmic-wrap.c` 的 MT6328 支持等，来自 MT6735 社区树）算作 V168 适配的一部分，每个版本分支都要有。

## 分支

| 分支 | 说明 | 状态 |
| --- | --- | --- |
| `main` | 只放内核（当前仅本 README 占位） | 占位 |
| `v168-7.0.10` | 上游 7.0.10 源码 + V168 适配（dts/defconfig、core、display、usb、soc/mfd、ASoC、power/thermal、input/iio、vcodec、connsys/gnss、watchdog/pstore + 后续 23 个修正）；**实机跑通**（zimage64 shim 路线） | 已创建（2026-12-19，PR #1，merge `7e01bb3c`）；基线 `ebcaed86a9`（注意：不是纯上游，见下）；用户态见 v168-ci `rootfs/`；CI：`build.yml` |
| `v168-7.3.9` | 上游 7.3.9 源码 + V168 适配：2026-12-24 按 `v168-7.0.10` 相对上游的差异整条重建——上游基线（7 个批次提交，与原包一致）+ 1 个「MT6735 / MT6328 社区支持」提交 + 44 个来自 `v168-7.0.10` 的 cherry-pick + 7 个 7.3.9 接口适配与实机修复提交（strncpy / of_gpio / cfg80211 / drm_panel_init 接口适配、`scoped_with_init_fs()` 固件读取、`u_serial` 慢关机），基线之上共 52 个 | **已上真机**：能启动 Debian 13、USB 网络与 **Wi-Fi 实机正常**（当前分支头 `955ee4720`）。`reboot` 慢关机（主机不读串口时 `u_serial` 缓冲堵死）已在内核修复、待新包复测；一次偶发「花屏 + USB 不枚举」（重刷恢复）仍观察。CI：v168-ci `build-7.3.9.yml`（artifact `v168-build-7.3.9`）；旧分支头备份在 `backup/v168-7.3.9-20261224` |
| `backup/v168-7.3.9-20261224` | 重建前的 `v168-7.3.9`（12 月 16–19 日的第一次尝试：连通性移植、暂停的 ccci、已回退的调试探针；从未启动过） | 只作备份，不再更新 |

里程碑用 tag 标记，例如 `v168-7.3.9-bringup1`。

> 推送说明：整树一次性推送的 pack 约 296 MB，经 gh-proxy 会被 `413` 拒绝；改用「按未压缩字节分成 ~250 MB 的若干提交，逐批推送」后成功（v168-7.3.9 共 7 个提交，最终树与上游完整树一致）。

## 换版本（把 V168 适配搬到新的上游版本）

1. 差异的基准是 **kernel.org 原包**，不是分支里的基线提交。`v168-7.0.10` 的基线 `ebcaed86a` 就混进了 61 个非上游文件（MT6735 / MT6328 社区支持集），以它为基准会漏掉这部分。相对原包的完整差异是 426 个文件。
2. 把原包做成 git tree 对象，用 `git diff-tree` 得到差异；新版本分支保留纯上游基线，在上面依次 cherry-pick 社区支持集和 V168 的每个提交（`-x` 保留来源），逐个解决与新版本上游的冲突。
3. 用 v168-ci 的 `build-<版本>.yml` 编译（`make -k` 一次报全错误），按报错做接口适配；每条内核线的 ccache 单独一份。
4. 旧分支头先推一个 `backup/…` 分支，再强推新分支。

详细步骤、冲突与接口适配清单见 v168-ci `docs/12-kernel-7.3.9-rebuild.md`。

## 首次建立版本分支

```bash
curl -LO https://cdn.kernel.org/pub/linux/kernel/v7.x/linux-7.3.9.tar.xz
tar xf linux-7.3.9.tar.xz && cd linux-7.3.9
git init -b v168-7.3.9
git remote add origin https://github.com/kesry-mobile/kernel.git
git add -A -f && git commit -m "linux 7.3.9: 上游源码基线"   # -f：把被内核 .gitignore 的 .* 规则挡住的 Documentation/.renames.txt 也收进来，保证与原包逐文件一致
git push -u origin v168-7.3.9
```

上游版本路径（`v7.x`）以 kernel.org 实际发布为准。

## 约束

- **禁止一切本地编译与本地 qemu**：内核/LK 等构建只在 CI 或远端构建机进行（构建工作流：v168-ci `.github/workflows/build.yml`（7.0.10）与 `build-7.3.9.yml`（7.3.9），各自带独立的 ccache）；本仓库只承载源码与补丁。
- 架构：SoC 是 64 位（A53/ARMv8-A），主线内核按 **arm64** 构建；不要被原厂 32 位内核/32 位 Android 用户态带偏——启动走 zimage64 shim（原厂 LK 不改），见 v168-ci `docs/7-不改LK启动Linux移植指南.md`；boot.img 参数（`kernel_addr=0x40200000`、cmdline/initrd 走 DTB）与 CI 见 v168-ci `.github/workflows/build.yml`。
- 只提交源码与适配补丁；编译产物（`*.o`、`vmlinux`、`*.dtb` 等）由 `.gitignore` 排除。
- 描述性文档（移植过程、坑位、分析）放 [v168-ci](https://github.com/kesry-mobile/v168-ci)，不放在本仓库。
