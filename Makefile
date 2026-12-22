# Makefile for Silicon Image 3x1x CAM SIM Driver (FreeBSD 4.11)

# 1. Name of the output binary kernel module (will output as silcam.ko)
KMOD=   silcam

# 2. Source files required for compilation
SRCS=   sil3x1x_cam.c
SRCS+=  device_if.h bus_if.h pci_if.h opt_cam.h opt_scsi.h

# 3. Compiler warnings and optimizations for late-90s/early-2000s GCC
CFLAGS+= -O2 -Wall -Werror -Wformat -DSIL_DEBUG=1

# 4. Pull in standard system kernel module building infrastructure blocks
.include <bsd.kmod.mk>
