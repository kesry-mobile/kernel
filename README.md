# kernel

V168 的内核仓库：只放内核，不放文档、脚本或打包产物。

V168 的 SoC 是 **MediaTek MT6737T**（4×Cortex-A53，ARMv8-A，**64 位**）。原机 Android 6 是 32 位用户态、原厂内核是 32 位 zImage（`kernel_addr=0x40008000`、`bootopt` 第三段 `32N2`）；本项目的主线内核按 **arm64** 构建，用 64 位 boot.img 布局（`kernel_addr=0x40080000`、`bootopt=64S3,32N2,64N2`），由打过补丁的 LK（v168-ci `lk/`，产物 `lk_64.bin`）引导——见 v168-ci `docs/3-64bit-chain.md`。

## 职责

- 提供能在 V168（MediaTek MT6737T，arm64）上启动的主线 Linux 内核。
- 每个待移植的上游版本对应一条分支：`v168-<上游版本>`，例如 `v168-7.3.9`。
- 分支起点 = 该版本上游 Linux 源码的首次上传，V168 的适配（设备树、驱动补丁、内核配置）叠加在其上。

## 分支

| 分支 | 说明 | 状态 |
| --- | --- | --- |
| `main` | 只放内核（当前仅本 README 占位） | 占位 |
| `v168-7.3.9` | 首个移植目标：上游 7.3.9 源码 + V168 适配（arm64 dts、`v168_defconfig`） | 已创建：上游基线 `b2f9b55`（分 7 批推送）；dts/defconfig `5ccb99f`；兜底 cmdline `856ec7c` |

里程碑用 tag 标记，例如 `v168-7.3.9-bringup1`。

> 推送说明：整树一次性推送的 pack 约 296 MB，经 gh-proxy 会被 `413` 拒绝；改用「按未压缩字节分成 ~250 MB 的若干提交，逐批推送」后成功（v168-7.3.9 共 7 个提交，最终树与上游完整树一致）。

## 首次建立版本分支

```bash
curl -LO https://cdn.kernel.org/pub/linux/kernel/v7.x/linux-7.3.9.tar.xz
tar xf linux-7.3.9.tar.xz && cd linux-7.3.9
git init -b v168-7.3.9
git remote add origin https://github.com/kesry-mobile/kernel.git
git add -A && git commit -m "linux 7.3.9: 上游源码基线"
git push -u origin v168-7.3.9
```

上游版本路径（`v7.x`）以 kernel.org 实际发布为准。

## 约束

- **禁止一切本地编译与本地 qemu**：内核/LK 等构建只在 CI 或远端构建机进行（构建工作流：v168-ci `.github/workflows/kernel.yml`，带 ccache）；本仓库只承载源码与补丁。
- 架构：SoC 是 64 位（A53/ARMv8-A），主线内核按 **arm64** 构建；不要被原厂 32 位内核/32 位 Android 用户态带偏——`boot.img` 的 64 位布局与 LK 补丁见 v168-ci `docs/3-64bit-chain.md`。
- 只提交源码与适配补丁；编译产物（`*.o`、`vmlinux`、`*.dtb` 等）由 `.gitignore` 排除。
- 描述性文档（移植过程、坑位、分析）放 [v168-ci](https://github.com/kesry-mobile/v168-ci)，不放在本仓库。
