/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 最小 conn_md_exp.h 替身（给 WMT 用）。
 *
 * 原厂 WMT 的 wmt_idc.h 在 CFG_WMT_LTE_COEX_HANDLING=1 时包含
 * <conn_md_exp.h>（conn_md 桥：AP<->MD 的 IDC 消息）。V168 没有移植
 * conn_md 驱动，这里只给出 WMT 用到的类型和空操作，保证编译；
 * 运行时 mtk_conn_md_bridge_* 返回 0，LTE 共存消息不会真正送出。
 * 真正的 conn_md_exp.h（带 port_ipc.h 的 ipc_ilm_t）在 ccci_include/ 里，
 * 供 eccci 使用；两者字段布局一致。
 */
#ifndef __CONN_MD_EXP_H_
#define __CONN_MD_EXP_H_

#include <linux/types.h>

typedef unsigned int uint32;
typedef unsigned char uint8;
typedef unsigned short uint16;

typedef enum {
	CONN_MD_ERR_NO_ERR = 0,
	CONN_MD_ERR_DEF_ERR = -1,
	CONN_MD_ERR_INVALID_PARAM = -2,
	CONN_MD_ERR_OTHERS = -4,
} CONN_MD_ERR_CODE;

typedef struct local_para {
	u8 ref_count;
	u8 _stub;
	u16 msg_len;
	u8 data[0];
} __packed local_para_struct;

typedef struct peer_buff {
	u16 pdu_len;
	u8 ref_count;
	u8 pb_resvered;
	u16 free_header_space;
	u16 free_tail_space;
	u8 data[0];
} __packed peer_buff_struct;

typedef struct {
	u32 src_mod_id;
	u32 dest_mod_id;
	u32 sap_id;
	u32 msg_id;
	struct local_para *local_para_ptr;
	struct peer_buff *peer_buff_ptr;
} ipc_ilm_t;

/* wmt_idc.h 里的 IPC 消息号（原厂 port_ipc.h 的定义，数值一致） */
typedef enum {
	IPC_L4C_MSG_ID_BEGIN = 0x80000000,
	IPC_L4C_MSG_ID_RANGE = 0x80,
	IPC_EL1_MSG_ID_BEGIN = IPC_L4C_MSG_ID_BEGIN + IPC_L4C_MSG_ID_RANGE,
	IPC_EL1_MSG_ID_RANGE = 0x20,
	IPC_CCCIIPC_MSG_ID_BEGIN = IPC_EL1_MSG_ID_BEGIN + IPC_EL1_MSG_ID_RANGE,
	IPC_CCCIIPC_MSG_ID_RANGE = 0x10,
	IPC_IPCORE_MSG_ID_BEGIN = IPC_CCCIIPC_MSG_ID_BEGIN + IPC_CCCIIPC_MSG_ID_RANGE,
	IPC_IPCORE_MSG_ID_RANGE = 0x8,
	IPC_MDT_MSG_ID_BEGIN = IPC_IPCORE_MSG_ID_BEGIN + IPC_IPCORE_MSG_ID_RANGE,
	IPC_MDT_MSG_ID_RANGE = 0x8,
	IPC_UFPM_MSG_ID_BEGIN = IPC_MDT_MSG_ID_BEGIN + IPC_MDT_MSG_ID_RANGE,
	IPC_UFPM_MSG_ID_RANGE = 0x18,
} CCCI_IPC_MSG_ID_RANGE;

/* 模块 ID（原厂 ccci_ipc_task_ID.h 的定义，数值一致） */
#define AP_UNIFY_ID_FLAG (1<<31)
#define MD_UNIFY_ID_FLAG (0<<31)
#define MD_MOD_L4C    0
#define MD_MOD_L4C_1  1
#define MD_MOD_L4C_2  2
#define MD_MOD_L4C_3  3
#define MD_MOD_AOMGR  4
#define MD_MOD_EL1    5
#define MD_MOD_MISCTA 6
#define MD_MOD_CCCIIPC 7
#define MD_MOD_IPCORE  8
#define MD_MOD_MDT     9
#define MD_MOD_UFPM    10
#define AP_IPC_AGPS   0
#define AP_IPC_DHCP   1
#define AP_IPC_GPS    2
#define AP_IPC_WMT    3
#define AP_IPC_MISCTA 4
#define AP_IPC_CCCIIPC 5
#define AP_IPC_GF      6
#define AP_IPC_PKTTRC  7
#define AP_IPC_USB     8
#define AP_MOD_AGPS   (AP_IPC_AGPS | AP_UNIFY_ID_FLAG)
#define AP_MOD_DHCP   (AP_IPC_DHCP | AP_UNIFY_ID_FLAG)
#define AP_MOD_GPS    (AP_IPC_GPS | AP_UNIFY_ID_FLAG)
#define AP_MOD_WMT    (AP_IPC_WMT | AP_UNIFY_ID_FLAG)
#define AP_MOD_MISCTA (AP_IPC_MISCTA | AP_UNIFY_ID_FLAG)
#define AP_MOD_CCCIIPC (AP_IPC_CCCIIPC | AP_UNIFY_ID_FLAG)
#define AP_MOD_GF      (AP_IPC_GF | AP_UNIFY_ID_FLAG)
#define AP_MOD_PKTTRC  (AP_IPC_PKTTRC | AP_UNIFY_ID_FLAG)
#define AP_MOD_USB     (AP_IPC_USB | AP_UNIFY_ID_FLAG)

typedef int (*CONN_MD_MSG_RX_CB)(ipc_ilm_t *ilm);

typedef struct {
	CONN_MD_MSG_RX_CB rx_cb;
} CONN_MD_BRIDGE_OPS, *P_CONN_MD_BRIDGE_OPS;

static inline int mtk_conn_md_bridge_reg(uint32 u_id, CONN_MD_BRIDGE_OPS *p_ops)
{
	return 0;
}
static inline int mtk_conn_md_bridge_unreg(uint32 u_id)
{
	return 0;
}
static inline int mtk_conn_md_bridge_send_msg(ipc_ilm_t *ilm)
{
	return 0;
}

#endif /* __CONN_MD_EXP_H_ */
