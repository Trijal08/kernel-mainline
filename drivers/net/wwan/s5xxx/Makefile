# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_S5XXX_MODEM) := s5xxx_modem.o
s5xxx_modem-y :=	s5xxx_pci.o \
			s5xxx_boot.o \
			s5xxx_pm.o \
			s5xxx_ring.o \
			s5xxx_port.o \
			s5xxx_netdev.o \
			s5xxx_gnss.o \
			s5xxx_trace.o

# for tracing framework to find s5xxx_trace.h
CFLAGS_s5xxx_trace.o := -I$(src)
