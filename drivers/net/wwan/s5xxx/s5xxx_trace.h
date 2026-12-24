/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM s5xxx

#if !defined(__S5XXX_TRACE_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __S5XXX_TRACE_H__

#include <linux/device.h>
#include <linux/tracepoint.h>

DECLARE_EVENT_CLASS(s5xxx_frame,
	TP_PROTO(struct device *dev, u8 ch, u16 cfg, const void *data, u32 len),
	TP_ARGS(dev, ch, cfg, data, len),
	TP_STRUCT__entry(
		__string(device, dev_name(dev))
		__field(u8, ch)
		__field(u16, cfg)
		__field(u32, len)
		__dynamic_array(u8, data, len)
	),
	TP_fast_assign(
		__assign_str(device);
		__entry->ch = ch;
		__entry->cfg = cfg;
		__entry->len = len;
		memcpy(__get_dynamic_array(data), data, len);
	),
	TP_printk("%s ch %#x cfg %#x len %u data %s", __get_str(device),
		  __entry->ch, __entry->cfg, __entry->len,
		  __print_hex_str(__get_dynamic_array(data), __entry->len))
);

DEFINE_EVENT(s5xxx_frame, s5xxx_tx,
	TP_PROTO(struct device *dev, u8 ch, u16 cfg, const void *data, u32 len),
	TP_ARGS(dev, ch, cfg, data, len));

DEFINE_EVENT(s5xxx_frame, s5xxx_rx,
	TP_PROTO(struct device *dev, u8 ch, u16 cfg, const void *data, u32 len),
	TP_ARGS(dev, ch, cfg, data, len));

#endif /* __S5XXX_TRACE_H__ */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE s5xxx_trace

#include <trace/define_trace.h>
