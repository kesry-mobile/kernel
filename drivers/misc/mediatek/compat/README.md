# connectivity/compat

主线内核缺失的接口/头文件兼容层（原厂 3.18 内核有、主线 7.3.9 没有的东西放这里）。
- 头文件按主线 include 路径命名（如 `linux/wakelock.h`），由 `connectivity/Makefile` 的
  `-I.../compat` 提供，源码里的 `#include <linux/wakelock.h>` 不用改。
- 只放「主线缺失」的兼容实现；主线已有 API 的差异直接改调用点（按主线要求改）。
