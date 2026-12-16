# kernel

V168 的内核仓库：只放内核，不放文档、脚本或打包产物。

## 职责

- 提供能在 V168（MediaTek MT6737T，32 位 ARM）上启动的主线 Linux 内核。
- 每个待移植的上游版本对应一条分支：`v168-<上游版本>`，例如 `v168-7.3.9`。
- 分支起点 = 该版本上游 Linux 源码的首次上传，V168 的适配（设备树、驱动补丁、内核配置）叠加在其上。

## 分支

| 分支 | 说明 | 状态 |
| --- | --- | --- |
| `main` | 只放内核（当前仅本 README 占位） | 占位 |
| `v168-7.3.9` | 首个移植目标：上游 7.3.9 源码 + V168 适配 | 未创建 |

里程碑用 tag 标记，例如 `v168-7.3.9-bringup1`。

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

- 32 位 ARM（armv7）：原机 boot.img 按 32 位打包（内核加载地址 `0x40008000`），首版不做 64 位。
- 只提交源码与适配补丁；编译产物（`*.o`、`vmlinux`、`*.dtb` 等）由 `.gitignore` 排除。
- 描述性文档（移植过程、坑位）放 [v168-ci](https://github.com/kesry-mobile/v168-ci)，不放在本仓库。
