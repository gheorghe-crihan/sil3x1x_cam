/*-
 * Copyright (c) 2026 Gheorghe Crihan.
 * All rights reserved.
 *
 * FreeBSD 4.11 CAM SIM driver for Silicon Image SiI 3112 / 3512 / 3114 SATA
 * controllers.
 * Features interrupt-driven bus master DMA (PRD table + bus_dma_tag_create).
 * Loosely based on U-Boot (mainly hardware initialization sequence) and
 * Linux sata_sil.c rather than the cluttered FreeBSD 5.x SATA layer.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/bus.h>
#include <sys/malloc.h>
#include <sys/conf.h>
#ifdef SIL_DEBUG
#include <sys/sysctl.h>
#include <machine/stdarg.h>     /* va_list (4.x) */
#endif /* SIL_DEBUG */
#include <sys/endian.h>

#include <machine/bus.h>
#include <machine/resource.h>
#include <machine/clock.h>
#include <sys/rman.h>
#include <vm/vm.h>
#include <vm/pmap.h>

#include <pci/pcireg.h>
#include <pci/pcivar.h>

#include <cam/cam.h>
#include <cam/cam_ccb.h>
#include <cam/cam_sim.h>
#include <cam/cam_xpt_sim.h>
#include <cam/cam_debug.h>
#include <cam/scsi/scsi_all.h>
#include <cam/scsi/scsi_da.h>
#include <cam/scsi/scsi_message.h>

/* PCI vendor & device IDs */
#define	PCI_VENDOR_CMD		0x1095
#define	PCI_DEVICE_SIL3112	0x3112
#define	PCI_DEVICE_SIL3512	0x3512
#define	PCI_DEVICE_SIL3114	0x3114

/* PCI config registers */
#define	SIL_PCI_BAR5	0x24

/* Global controller registers (BAR5 offsets) */
#define	SIL_SYSCFG	0x0048
/*
 * SYSCFG bits 22/23 (24/25 on 3114) are channel IRQ MASKS:
 * 1 = interrupt DISABLED (see Linux sata_sil.c). Keep masked until
 * bus_setup_intr(): a link already up since BIOS will raise a SATA IRQ
 * before our handler exists -- level-triggered IRQ storm.
 */
#define	SIL_SYSCFG_CH0_INT_MASK	0x00400000
#define	SIL_SYSCFG_CH1_INT_MASK	0x00800000
#define	SIL_SYSCFG_CH2_INT_MASK	0x01000000
#define	SIL_SYSCFG_CH3_INT_MASK	0x02000000

/* Per-Port register offsets from port base */
#define	SIL_BMDMA_CMD		0x00
#define	SIL_BMDMA_STATUS	0x02
#define	SIL_BMDMA_PRD_TABLE	0x04

/* BMDMA command register bits */
#define	SIL_BMDMA_CMD_START	0x01
/* 1 = Write to device (read from memory) */
#define	SIL_BMDMA_CMD_WRITE	0x08
/* Route SATA/DMA IRQ to PCI INTA via bmdma2 */
#define	SIL_INTR_STEERING	0x02

/* BMDMA status register bits */
#define	SIL_BMDMA_STAT_ACT	0x01    /* DMA active */
#define	SIL_BMDMA_STAT_ERR	0x02    /* DMA error */
#define	SIL_BMDMA_STAT_INT	0x04    /* Interrupt pending */
#define	SIL_BMDMA_STAT_DRV0	0x20    /* Drive 0 DMA capable */

/* IDE taskfile registers (relative to port base) */
#define	SIL_TF_DATA		0x80
#define	SIL_TF_ERROR		0x81
#define	SIL_TF_FEATURES		0x81
#define	SIL_TF_SECCNT		0x82
#define	SIL_TF_LBALOW		0x83
#define	SIL_TF_LBAMID		0x84
#define	SIL_TF_LBAHIGH		0x85
#define	SIL_TF_DEVICE		0x86
#define	SIL_TF_STATUS		0x87
#define	SIL_TF_COMMAND		0x87
#define	SIL_TF_ALTSTATUS	0x8A
#define	SIL_TF_DEVCTL		0x8A

/* FIFO & FIS configuration registers */
#define	SIL_FIFO_CFG	0x40
#define	SIL_SFIS_CFG	0x4C

/* SATA PHY / SCR registers (relative to port base) */
#define	SIL_SCR_SCONTROL	0x100
#define	SIL_SCR_SSTATUS		0x104
#define	SIL_SCR_SERROR		0x108

/* ATA status bits */
#define	ATA_S_ERR	0x01
#define	ATA_S_DRQ	0x08
#define	ATA_S_DSC	0x10
#define	ATA_S_DF	0x20
#define	ATA_S_DRDY	0x40
#define	ATA_S_BSY	0x80

/* ATA control bits */
#define	ATA_D_NIEN	0x02
#define	ATA_D_SRST	0x04
#define	ATA_D_HOB	0x80

/* ATA device register */
#define	ATA_DEV_LBA	0x40
#define	ATA_DEV_MASTER	0x00

/* ATA commands */
#define	ATA_CMD_READ_PIO	0x20
#define	ATA_CMD_READ_PIO_EXT	0x24
#define	ATA_CMD_READ_DMA_EXT	0x25
#define	ATA_CMD_WRITE_PIO	0x30
#define	ATA_CMD_WRITE_PIO_EXT	0x34
#define	ATA_CMD_WRITE_DMA_EXT	0x35
#define	ATA_CMD_READ_DMA	0xC8
#define	ATA_CMD_WRITE_DMA	0xCA
#define	ATA_CMD_FLUSH_CACHE	0xE7
#define	ATA_CMD_FLUSH_CACHE_EXT	0xEA
#define	ATA_CMD_IDENTIFY	0xEC
#define	ATA_CMD_SET_FEATURES	0xEF

/* ATA set features subcommands */
#define	ATA_SF_SETXFER	0x03
#define	ATA_XFER_UDMA_6	0x46    /* UDMA 133 / SATA 150 */

/* SStatus / SControl definitions */
#define	SSTATUS_DET_MASK	0x0000000F
#define	SSTATUS_DET_ESTABLISHED	0x00000003
#define	SCONTROL_DET_INIT	0x00000001
#define	SCONTROL_DET_NONE	0x00000000
#define	SCONTROL_SPD_GEN1	0x00000010      /* Limit to 1.5 Gbps (SATA-I) */
#define	SCONTROL_IPM_DISABLE	0x00000300

/* Driver limits and constants */
#define	SIL_MAX_PORTS		4
#define	SIL_PRD_ENTRIES		256
#define	SIL_PRD_EOT		0x80000000U
/* Leave room for 64KB boundary splitting */
#define	SIL_MAX_SEGS		255
#define	SIL_DMA_BOUNDARY	0x10000 /* 64KB PRD segment boundary */
/* 15-sector silicon quirk on 3112/3512 rev < 0x02 */
#define	SIL_MAX_IOSIZE_REV1	(15 * 512)
#define	SIL_MAX_IOSIZE_NORMAL	(256 * 512)     /* 128KB standard max I/O */
#define	SIL_DMA_TIMEOUT_HZ	(hz * 10)       /* 10-second command timeout */

/* SCSI-3 / SBC opcodes missing from FreeBSD 4.11 <cam/scsi/scsi_all.h> */
#ifndef READ_12
#define	READ_12		0xA8
#endif
#ifndef WRITE_12
#define	WRITE_12	0xAA
#endif
#ifndef READ_16
#define	READ_16		0x88
#endif
#ifndef WRITE_16
#define	WRITE_16	0x8A
#endif
#ifndef SERVICE_ACTION_IN
#define	SERVICE_ACTION_IN	0x9E
#endif
#ifndef SRC16_READ_CAPACITY
#define	SRC16_READ_CAPACITY	0x10
#endif

/* SFF-8038i Physical Region Descriptor (PRD) entry */
struct sil_prd {
	u_int32_t addr;
	u_int32_t count; /* Byte count (0 = 64KB) | SIL_PRD_EOT */
} __packed;

struct sil_softc;
struct sil_port_map;

struct sil_port {
	struct sil_softc	*sc;
	int			port_num;
	const struct sil_port_map *pm; /* register map of this channel */
	u_long			spurious_acks; /* IRQs acked outside DMA */
	int			present;
	int			lba48;
	int			dma_capable;
	/* SCSI_REV_2 (0x02) vs SCSI-3 SPC (0x03) */
	u_int8_t		scsi_rev;
	/* SID_Sync | SID_WBus16 when sync/wide */
	u_int8_t		inq_flags;
	/* CAM sync_period (4ns units; 0 = async) */
	u_int8_t		sync_period;
	u_int8_t		sync_offset; /* CAM sync_offset (0 = async) */
	/* MSG_EXT_WDTR_BUS_8_BIT or _16_BIT */
	u_int8_t		bus_width;
	u_int64_t		sectors;
	u_int32_t		sector_size;
	char			model[41];
	char			serial[21];
	char			firmware[9];

	/* Bus master DMA resources */
	bus_dma_tag_t		prd_tag;
	bus_dmamap_t		prd_map;
	struct sil_prd		*prd_table;
	bus_addr_t		prd_busaddr;

	bus_dma_tag_t		data_tag;
	bus_dmamap_t		data_map;

	/* Active interrupt-driven command state */
	union ccb		*active_ccb;
	/* 0 = read from dev, 1 = write to dev */
	int			dma_dir;
	int			dma_active;
	/* 1 if data_map is loaded via bus_dmamap_load */
	int			dma_mapped;
	u_int64_t		cur_lba;
	u_int32_t		rem_sectors;
	u_int16_t		cur_sectors;
	u_int8_t		*cur_buf;
	int			sg_idx;
	bus_size_t		sg_off;
	struct callout_handle	timeout_ch;
};


struct sil_softc {
	device_t	dev;
	u_int16_t	devid;
	u_int8_t	revid;
	int		num_ports;
	u_int32_t	max_iosize;

	int		mem_rid;
	struct resource	*mem_res;
	bus_space_tag_t	bst;
	bus_space_handle_t bsh;

	int		irq_rid;
	struct resource	*irq_res;
	void		*irq_handle;

	bus_dma_tag_t	parent_dma_tag;

	struct cam_sim	*sim;
	struct cam_path	*path;
	struct sil_port	ports[SIL_MAX_PORTS];
};

/*
 * Per-channel register map in BAR5. The map is flat and non-linear:
 * taskfile, BMDMA, FIFO/SFIS and SCR live at unrelated offsets
 * (Linux sata_sil.c / SiI3112A datasheet).
 */
struct sil_port_map {
	bus_size_t tf; /* start of taskfile (DATA) */
	bus_size_t bmdma; /* SFF-8038i cmd/status/PRD */
	bus_size_t fifo; /* FIFO Valid Byte Count and Control */
	bus_size_t scr; /* SStatus; SError = +4, SControl = +8 */
	bus_size_t sien; /* SATA Interrupt Enable */
	bus_size_t bmdma2; /* SFF-8038i MMIO cmd/status #2 */
	bus_size_t xmode; /* data transfer mode register */
	bus_size_t sfis; /* SFISCfg */
};

static const struct sil_port_map sil_pm[SIL_MAX_PORTS] = {
	/* tf     bmdma  fifo   scr     sien   sfis  */
	{ 0x80,   0x00,  0x40,  0x100,  0x148, 0x10, 0xB4, 0x14C },   /* ch0 */
	{ 0xC0,   0x08,  0x44,  0x180,  0x1C8, 0x18, 0xF4, 0x1CC },   /* ch1 */
	/* ch2 (3114) */
	{ 0x280,  0x210, 0x240, 0x300,  0x348, 0x210, 0x2B4, 0x34C },
	/* ch3 (3114) */
	{ 0x2C0,  0x218, 0x244, 0x380,  0x3C8, 0x218, 0x2F4, 0x3CC }
};

/*
 * Translate a logical register constant into an absolute BAR5 offset.
 * All per-port accessors go through this dispatcher.
 */
static bus_size_t
sil_addr(struct sil_port *port, bus_size_t reg)
{
	if (reg < 0x10)                        /* BMDMA block */
		return port->pm->bmdma + reg;
	if (reg == 0x40)                       /* FIFO cfg */
		return port->pm->fifo;
	if (reg == 0x4C)                       /* SFISCfg */
		return port->pm->sfis;
	if (reg >= 0x80 && reg < 0x90)         /* taskfile */
		return port->pm->tf + (reg - 0x80);
	if (reg >= 0x100 && reg <= 0x108)      /* SCR block */
		return port->pm->scr + (reg - 0x100);
	return reg;                            /* global (SYSCFG etc.) */
}

/* Forward declarations */
static int      sil_probe(device_t dev);
static int      sil_attach(device_t dev);
static int      sil_detach(device_t dev);
static void     sil_intr(void *arg);
static void     sil_timeout(void *arg);

static int      sil_init_controller(struct sil_softc *sc);
static int      sil_init_port_dma(struct sil_softc *sc, struct sil_port *port);
static void     sil_free_port_dma(struct sil_port *port);
static int      sil_init_port(struct sil_softc *sc, struct sil_port *port);
static int      sil_phy_reset(struct sil_port *port);
static int      sil_identify_device(struct sil_port *port);
static int      sil_set_udma_mode(struct sil_port *port);

static void     sil_action(struct cam_sim *sim, union ccb *ccb);
static void     sil_poll(struct cam_sim *sim);
static void     sil_pio_rw(struct sil_port *port, union ccb *ccb,
		    u_int64_t lba, u_int32_t count, int is_write);
static void     sil_start_dma_rw(struct sil_port *port, union ccb *ccb,
		    u_int64_t lba, u_int32_t count, int is_write);
static void     sil_dmamap_cb(void *arg, bus_dma_segment_t *segs,
		    int nsegs, int error);
static void     sil_issue_next_chunk(struct sil_port *port);
static void     sil_finish_dma(struct sil_port *port, int status_err);
static int      sil_flush_cache(struct sil_port *port);

/* Register access helpers */
static __inline u_int8_t
sil_read1(struct sil_port *port, bus_size_t reg)
{
	return bus_space_read_1(port->sc->bst, port->sc->bsh, sil_addr(port,
	    reg));
}

static __inline void
sil_write1(struct sil_port *port, bus_size_t reg, u_int8_t val)
{
	bus_space_write_1(port->sc->bst, port->sc->bsh, sil_addr(port, reg),
	    val);
}

static __inline u_int16_t
sil_read2(struct sil_port *port, bus_size_t reg)
{
	return bus_space_read_2(port->sc->bst, port->sc->bsh, sil_addr(port,
	    reg));
}

static __inline void
sil_write2(struct sil_port *port, bus_size_t reg, u_int16_t val)
{
	bus_space_write_2(port->sc->bst, port->sc->bsh, sil_addr(port, reg),
	    val);
}

static __inline u_int32_t
sil_read4(struct sil_port *port, bus_size_t reg)
{
	return bus_space_read_4(port->sc->bst, port->sc->bsh, sil_addr(port,
	    reg));
}

static __inline void
sil_write4(struct sil_port *port, bus_size_t reg, u_int32_t val)
{
	bus_space_write_4(port->sc->bst, port->sc->bsh, sil_addr(port, reg),
	    val);
}

static __inline u_int32_t
sil_gread4(struct sil_softc *sc, bus_size_t reg)
{
	return bus_space_read_4(sc->bst, sc->bsh, reg);
}

static __inline void
sil_gwrite4(struct sil_softc *sc, bus_size_t reg, u_int32_t val)
{
	bus_space_write_4(sc->bst, sc->bsh, reg, val);
}

static __inline u_int64_t
sil_scsi_8btou64(u_int8_t *p)
{
	return ((u_int64_t)scsi_4btoul(p) << 32) | scsi_4btoul(p + 4);
}

static __inline void
sil_scsi_u64to8b(u_int64_t val, u_int8_t *p)
{
	scsi_ulto4b((u_int32_t)(val >> 32), p);
	scsi_ulto4b((u_int32_t)(val & 0xffffffffULL), p + 4);
}

#ifdef SIL_DEBUG
/*
 * Debug instrumentation: hw.sil.debug
 *   0 = off, 1 = boot trace, 2 = +IRQ/CAM paths, 3 = (reserved) +reg dumps.
 * hw.sil.debug=3 can be set at the loader prompt before boot
 * ("OK set hw.sil.debug=3") to catch boot-time hangs.
 */
static int sil_debug = 0;
SYSCTL_NODE(_hw, OID_AUTO, sil, CTLFLAG_RW, 0, "SiI 3112/3512/3114");
SYSCTL_INT(_hw_sil, OID_AUTO, debug, CTLFLAG_RW, &sil_debug, 0,
    "SiI debug level");

static void
sil_tunable(void *arg)
{
	TUNABLE_INT_FETCH("hw.sil.debug", &sil_debug);
}
SYSINIT(sil_tune, SI_SUB_TUNABLES, SI_ORDER_ANY, sil_tunable, NULL);

static void        sil_dprintf(struct sil_softc *sc, int lvl, const char *fmt,
    ...)
					__printflike(3, 4);

static void
sil_dprintf(struct sil_softc *sc, int lvl, const char *fmt, ...)
{
	va_list ap;

	if (sil_debug < lvl)
		return;
	printf("sil: ");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
}
#else /* !SIL_DEBUG */
#define	sil_dprintf(args...)	do { } while (0)
#endif /* SIL_DEBUG */

static int
sil_wait_status(struct sil_port *port, u_int8_t mask, u_int8_t val, int
    timeout_us)
{
	u_int8_t st = 0;
	int i;

	for (i = 0; i < timeout_us; i += 10) {
		st = sil_read1(port, SIL_TF_ALTSTATUS);
		if ((st & mask) == val)
			return 0;
		DELAY(10);
	}
	sil_dprintf(port->sc, 1,
	"port %d: wait_status timeout: mask=0x%02x want=0x%02x, ALTSTAT=0x%02x (%d us)\n",
	port->port_num, mask, val, st, timeout_us);
	return ETIMEDOUT;
}

static void
sil_ata_swap_string(char *dst, const u_int16_t *src, int words)
{
	int i;
	for (i = 0; i < words; i++) {
		dst[i * 2]     = (src[i] >> 8) & 0xff;
		dst[i * 2 + 1] = src[i] & 0xff;
	}
	dst[words * 2] = '\0';
	for (i = words * 2 - 1; i >= 0 && dst[i] == ' '; i--)
		dst[i] = '\0';
}

/*
 * U-Boot style global controller initialization (sata_sil.c)
 */
static int
sil_init_controller(struct sil_softc *sc)
{
	u_int32_t syscfg;
	int i;

	/*
	 * Mask channel IRQs for the whole probing phase. No global SWRESET:
	 * the U-Boot sequence does not issue one, and resetting the FIS
	 * engines while a link negotiated by BIOS is still up is asking
	 * for a wedged PCI transaction.
	 */
	syscfg = sil_gread4(sc, SIL_SYSCFG);
	syscfg |= (SIL_SYSCFG_CH0_INT_MASK | SIL_SYSCFG_CH1_INT_MASK);
	if (sc->devid == PCI_DEVICE_SIL3114)
		syscfg |= (SIL_SYSCFG_CH2_INT_MASK | SIL_SYSCFG_CH3_INT_MASK);
	sil_gwrite4(sc, SIL_SYSCFG, syscfg);
	DELAY(10000);

	/* SIEN (SATA interrupt enable, hotplug-class sources): off as well */
	for (i = 0; i < sc->num_ports; i++)
		sil_gwrite4(sc, sil_pm[i].sien, 0);
	DELAY(10000);

	return 0;
}

/*
 * U-Boot style SATA PHY out-of-band reset & link detection
 */
static int
sil_phy_reset(struct sil_port *port)
{
	u_int32_t sstatus, scontrol;
	int i;

	/* Clear pending SError bits */
	sil_write4(port, SIL_SCR_SERROR, 0xffffffff);

	sstatus = sil_read4(port, SIL_SCR_SSTATUS);
	if ((sstatus & SSTATUS_DET_MASK) == 0x1)
		sil_write4(port, SIL_SCR_SERROR, 0xffffffff);
	if ((sstatus & SSTATUS_DET_MASK) == SSTATUS_DET_ESTABLISHED) {
		sil_dprintf(port->sc, 1,
		    "port %d: BIOS link already up (SSTATUS=0x%08x), skipping COMRESET\n", port->port_num, sstatus);
		DELAY(10000);
		return 0;
	}
	sil_dprintf(port->sc, 1, "port %d: COMRESET (clamped to 1.5Gbps)\n",
	    port->port_num);

	/* Assert COMRESET (DET = 1), keeping >= 10 us */
	scontrol = SCONTROL_DET_INIT | SCONTROL_SPD_GEN1 | SCONTROL_IPM_DISABLE;
	sil_write4(port, SIL_SCR_SCONTROL, scontrol);
	DELAY(10000);

	/* De-assert COMRESET (DET = 0) */
	scontrol = SCONTROL_DET_NONE | SCONTROL_SPD_GEN1 | SCONTROL_IPM_DISABLE;
	sil_write4(port, SIL_SCR_SCONTROL, scontrol);

	/* Disk spin-up can take up to ~10s, polling up to 5s */
	for (i = 0; i < 5000; i++) {
		DELAY(1000);
		sstatus = sil_read4(port, SIL_SCR_SSTATUS);
		if ((sstatus & SSTATUS_DET_MASK) == 0x1)
			sil_write4(port, SIL_SCR_SERROR, 0xffffffff);
		if ((sstatus & SSTATUS_DET_MASK) == SSTATUS_DET_ESTABLISHED) {
			sil_dprintf(port->sc, 1,
			    "port %d: link up after %d ms\n",
		port->port_num, i);
			sil_write4(port, SIL_SCR_SERROR, 0xffffffff);
			/* Wait for the FIS engine to settle before touching
			 * the taskfile */
			DELAY(100000);
			return 0;
		}
	}

	sil_dprintf(port->sc, 1,
	"port %d: no link after COMRESET: SSTATUS=0x%08x, SERROR=0x%08x\n",
	port->port_num, sil_read4(port, SIL_SCR_SSTATUS),
	sil_read4(port, SIL_SCR_SERROR));
	return ENXIO;
}

/*
 * Configure UDMA133 / SATA150 transfer mode via SET FEATURES
 */
static int
sil_set_udma_mode(struct sil_port *port)
{
	u_int8_t st;

	if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 500000) != 0)
		return EIO;

	sil_dprintf(port->sc, 2, "port %d: SETXFER\n", port->port_num);
	sil_write1(port, SIL_TF_DEVICE, ATA_DEV_MASTER | ATA_DEV_LBA);
	sil_write1(port, SIL_TF_FEATURES, ATA_SF_SETXFER);
	sil_write1(port, SIL_TF_SECCNT, ATA_XFER_UDMA_6);
	sil_write1(port, SIL_TF_COMMAND, ATA_CMD_SET_FEATURES);

	DELAY(400);
	if (sil_wait_status(port, ATA_S_BSY, 0, 500000) != 0)
		return EIO;

	st = sil_read1(port, SIL_TF_STATUS);
	if (st & (ATA_S_ERR | ATA_S_DF))
		return EIO;
	{
		u_int32_t xm = sil_gread4(port->sc, port->pm->xmode);
		xm = (xm & ~0x33) | 0x03; /* Dev0 = UDMA */
		sil_gwrite4(port->sc, port->pm->xmode, xm);
		(void)sil_gread4(port->sc, port->pm->xmode);
	}
	return 0;
}

/*
 * Issue ATA IDENTIFY DEVICE (0xEC) via PIO
 */
static int
sil_identify_device(struct sil_port *port)
{
	u_int16_t id[256];
	u_int8_t st;
	int i;

	sil_dprintf(port->sc, 2, "port %d: IDENTIFY begin\n", port->port_num);

	if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 2000000) != 0)
		return ETIMEDOUT;

	/* Mask interrupts during polled IDENTIFY */
	sil_write1(port, SIL_TF_DEVCTL, ATA_D_NIEN);
	sil_write1(port, SIL_TF_DEVICE, ATA_DEV_MASTER | ATA_DEV_LBA);
	sil_write1(port, SIL_TF_SECCNT, 0);
	sil_write1(port, SIL_TF_LBALOW, 0);
	sil_write1(port, SIL_TF_LBAMID, 0);
	sil_write1(port, SIL_TF_LBAHIGH, 0);
	sil_write1(port, SIL_TF_COMMAND, ATA_CMD_IDENTIFY);

	DELAY(400);
	sil_dprintf(port->sc, 2, "port %d: IDENTIFY: BSY wait\n",
	    port->port_num);
	if (sil_wait_status(port, ATA_S_BSY, 0, 2000000) != 0)
		return ETIMEDOUT;

	st = sil_read1(port, SIL_TF_STATUS);
	if (st & ATA_S_ERR)
		return EIO;

	if (sil_wait_status(port, ATA_S_DRQ, ATA_S_DRQ, 500000) != 0)
		return EIO;

	sil_dprintf(port->sc, 2, "port %d: IDENTIFY: reading data\n",
	port->port_num);
	for (i = 0; i < 256; i++)
		id[i] = sil_read2(port, SIL_TF_DATA);

	/* Clear status and re-enable device interrupts (nIEN = 0) */
	(void)sil_read1(port, SIL_TF_STATUS);
	sil_write1(port, SIL_TF_DEVCTL, 0);

	sil_ata_swap_string(port->serial, &id[10], 10);
	sil_ata_swap_string(port->firmware, &id[23], 4);
	sil_ata_swap_string(port->model, &id[27], 20);

	/* Check DMA capability (word 49 bit 8) */
	port->dma_capable = (id[49] & (1 << 8)) ? 1 : 0;

	/* Check LBA48 support (word 83 bit 10) */
	if ((id[83] & 0xC000) == 0x4000 && (id[83] & (1 << 10))) {
		port->lba48 = 1;
		port->sectors = ((u_int64_t)id[103] << 48) |
						((u_int64_t)id[102] << 32) |
						((u_int64_t)id[101] << 16) |
						(u_int64_t)id[100];
	} else {
		port->lba48 = 0;
		port->sectors = ((u_int32_t)id[61] << 16) | (u_int32_t)id[60];
	}

	port->sector_size = 512;
	if (port->sectors == 0)
		return ENXIO;

	/*
	 * Classify device class and negotiated SPI parameters per port from
	 * ATA IDENTIFY word 76 (bit 2 = SATA Gen2 3.0Gbps, bit 8 = NCQ).
	 * Pure SATA-1.0 devices (e.g. Gigabyte i-RAM) -> SCSI-2;
	 * SATA-II/III / NCQ devices (e.g. WD Blue SA510) -> SCSI-3.
	 */
	{
		u_int16_t sata_cap = (id[76] != 0xffff) ? id[76] : 0;

		if (port->dma_capable && (sata_cap & ((1 << 2) | (1 << 8)))) {
			port->scsi_rev = 0x03;              /* SCSI-3 (SPC) */
			port->inq_flags = SID_Sync | SID_WBus16;
			port->bus_width = MSG_EXT_WDTR_BUS_16_BIT;
			/* 160.000 MB/s in CAM */
			port->sync_period = 9;
			port->sync_offset = 15;
		} else if (port->dma_capable) {
			port->scsi_rev = SCSI_REV_2;        /* SCSI-2 */
			port->inq_flags = SID_Sync | SID_WBus16;
			port->bus_width = MSG_EXT_WDTR_BUS_16_BIT;
			/* ~66.666 MB/s in CAM */
			port->sync_period = 15;
			port->sync_offset = 15;
		} else {
			port->scsi_rev = SCSI_REV_2;
			port->inq_flags = 0;
			port->bus_width = MSG_EXT_WDTR_BUS_8_BIT;
			port->sync_period = 0;
			port->sync_offset = 0;
		}
	}

	sil_dprintf(port->sc, 1, "port %d: IDENTIFY done: %s\n",
	port->port_num, port->model);
	return 0;
}

/*
 * Initialize per-port hardware and U-Boot errata workarounds
 */
static int
sil_init_port(struct sil_softc *sc, struct sil_port *port)
{
	u_int32_t tmp;

	sil_dprintf(sc, 2, "port %d: init begin\n", port->port_num);
	sil_dprintf(sc, 1,
	    "port %d: BIOS state: SSTATUS=0x%08x SERROR=0x%08x SCONTROL=0x%08x\n", port->port_num, sil_read4(port, SIL_SCR_SSTATUS), sil_read4(port, SIL_SCR_SERROR), sil_read4(port, SIL_SCR_SCONTROL));

	/* Clear any stale BMDMA state & interrupts */
	sil_write1(port, SIL_BMDMA_CMD, 0);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2, 0);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2 + 2,
	SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR | SIL_BMDMA_STAT_INT);
	sil_write1(port, SIL_BMDMA_STATUS,
	SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR | SIL_BMDMA_STAT_INT);

	sil_dprintf(sc, 1, "port %d: init: fifo cfg\n", port->port_num);

	/* U-Boot FIFO & PCI burst configuration */
	tmp = sil_read4(port, SIL_FIFO_CFG);
	if (sc->devid == PCI_DEVICE_SIL3114) {
		/* 4-DWORD burst: low latency on 3114 */
		tmp = (tmp & 0xffff0000) | 0x00000404;
	} else {
		/* 1-DWORD threshold: 3112/3512 rev 0x01 tail stall */
		tmp = (tmp & 0xffff0000) | 0x00000101;
	}
	sil_write4(port, SIL_FIFO_CFG, tmp);

	sil_dprintf(sc, 1, "port %d: init: sfis cfg\n", port->port_num);

	/* U-Boot SFISCfg: R_ERR on DMA Activate FIS errata workaround */
	tmp = sil_read4(port, SIL_SFIS_CFG);
	tmp &= ~0x00000007;
	tmp |= 0x00000004;
	sil_write4(port, SIL_SFIS_CFG, tmp);

	/* Reset SATA PHY & detect drive */
	if (sil_phy_reset(port) != 0)
		return ENXIO;

	/*
	 * COMRESET already reset the device; legacy SRST is redundant on
	 * SATA, and touching the taskfile too early can wedge the 3112.
	 * Just wait for the device to become ready (spec allows ~10s).
	 */
	sil_dprintf(sc, 1, "port %d: wait for device ready\n", port->port_num);
	if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 10000000) != 0) {
		sil_dprintf(sc, 1, "port %d: device not ready after COMRESET\n",
	    port->port_num);
		return ENXIO;
	}

	if (sil_identify_device(port) != 0)
		return ENXIO;

	/* Configure UDMA6 (SATA150) if supported */
	if (port->dma_capable)
		(void)sil_set_udma_mode(port);

	port->present = 1;
	device_printf(sc->dev,
	"port %d: <%s> Serial <%s> %llu MB (%s, %s)\n",
	port->port_num, port->model, port->serial,
	(unsigned long long)((port->sectors * 512ULL) / (1024ULL * 1024ULL)),
	port->lba48 ? "LBA48" : "LBA28",
	port->dma_capable ? "BMDMA/UDMA133" : "PIO");

	return 0;
}

/*
 * bus_dmamap_load callback to obtain physical address of PRD table
 */
static void
sil_prd_addr_cb(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{
	bus_addr_t *paddr = (bus_addr_t *)arg;

	if (error == 0 && nsegs == 1)
		*paddr = segs[0].ds_addr;
}

/*
 * Allocate bus master DMA tags, maps, and PRD table per port
 */
static int
sil_init_port_dma(struct sil_softc *sc, struct sil_port *port)
{
	size_t prd_size = sizeof(struct sil_prd) * SIL_PRD_ENTRIES;
	int error;

	callout_handle_init(&port->timeout_ch);

	/*
	 * 1. Create DMA tag for the PRD table itself:
	 *    - 32-bit addressable
	 *    - 4-byte aligned, must not cross a 64KB boundary
	 *    - single contiguous segment
	 */
	error = bus_dma_tag_create(
	sc->parent_dma_tag,             /* parent */
	4,                              /* alignment (4 bytes) */
	SIL_DMA_BOUNDARY,               /* boundary (64KB) */
	BUS_SPACE_MAXADDR_32BIT,        /* lowaddr */
	BUS_SPACE_MAXADDR,              /* highaddr */
	NULL, NULL,                     /* filter, filterarg */
	prd_size,                       /* maxsize */
	1,                              /* nsegments */
	prd_size,                       /* maxsegsz */
	0,                              /* flags */
	&port->prd_tag);
	if (error != 0) {
		device_printf(sc->dev,
		    "port %d: failed to create PRD DMA tag (%d)\n",
	    port->port_num, error);
		return error;
	}

	error = bus_dmamem_alloc(port->prd_tag, (void **)&port->prd_table,
	BUS_DMA_NOWAIT | BUS_DMA_ZERO, &port->prd_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "port %d: failed to alloc PRD memory (%d)\n",
	    port->port_num, error);
		bus_dma_tag_destroy(port->prd_tag);
		port->prd_tag = NULL;
		return error;
	}

	port->prd_busaddr = 0;
	error = bus_dmamap_load(port->prd_tag, port->prd_map, port->prd_table,
	prd_size, sil_prd_addr_cb, &port->prd_busaddr, BUS_DMA_NOWAIT);
	if (error != 0 || port->prd_busaddr == 0) {
		device_printf(sc->dev,
		    "port %d: failed to load PRD DMA map (%d)\n",
	    port->port_num, error);
		bus_dmamem_free(port->prd_tag, port->prd_table, port->prd_map);
		bus_dma_tag_destroy(port->prd_tag);
		port->prd_tag = NULL;
		return error ? error : ENOMEM;
	}

	/*
	 * 2. Create DMA tag for data buffers mapped
	 *    - 32-bit addressable (SFF-8038i PRDs use 32-bit physical
	 * addresses)
	 *    - Even byte alignment (2 bytes)
	 *    - 64KB boundary per PRD segment
	 */
	error = bus_dma_tag_create(
	sc->parent_dma_tag,             /* parent */
	2,                              /* alignment (word aligned) */
	SIL_DMA_BOUNDARY,               /* boundary (64KB) */
	BUS_SPACE_MAXADDR_32BIT,        /* lowaddr */
	BUS_SPACE_MAXADDR,              /* highaddr */
	NULL, NULL,                     /* filter, filterarg */
	sc->max_iosize,                 /* maxsize */
	SIL_MAX_SEGS,                   /* nsegments */
	SIL_DMA_BOUNDARY,               /* maxsegsz (64KB) */
	BUS_DMA_ALLOCNOW,               /* flags */
	&port->data_tag);
	if (error != 0) {
		device_printf(sc->dev,
		    "port %d: failed to create data DMA tag (%d)\n",
	    port->port_num, error);
		sil_free_port_dma(port);
		return error;
	}

	error = bus_dmamap_create(port->data_tag, 0, &port->data_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "port %d: failed to create data DMA map (%d)\n",
	    port->port_num, error);
		bus_dma_tag_destroy(port->data_tag);
		port->data_tag = NULL;
		sil_free_port_dma(port);
		return error;
	}

	return 0;
}

static void
sil_free_port_dma(struct sil_port *port)
{
	if (port->data_tag != NULL) {
		if (port->data_map != NULL) {
			bus_dmamap_destroy(port->data_tag, port->data_map);
			port->data_map = NULL;
		}
		bus_dma_tag_destroy(port->data_tag);
		port->data_tag = NULL;
	}

	if (port->prd_tag != NULL) {
		if (port->prd_table != NULL) {
			bus_dmamap_unload(port->prd_tag, port->prd_map);
			bus_dmamem_free(port->prd_tag, port->prd_table,
			    port->prd_map);
			port->prd_table = NULL;
		}
		bus_dma_tag_destroy(port->prd_tag);
		port->prd_tag = NULL;
	}
}

/*
 * PCI Probe / Attach / Detach
 */
static int
sil_probe(device_t dev)
{
	u_int16_t vendor = pci_get_vendor(dev);
	u_int16_t device = pci_get_device(dev);

	if (vendor != PCI_VENDOR_CMD)
		return ENXIO;

	switch (device) {
	case PCI_DEVICE_SIL3112:
		device_set_desc(dev,
		    "Silicon Image SiI 3112 SATA Controller (CAM BMDMA)");
		return 0;
	case PCI_DEVICE_SIL3512:
		device_set_desc(dev,
		    "Silicon Image SiI 3512 SATA Controller (CAM BMDMA)");
		return 0;
	case PCI_DEVICE_SIL3114:
		device_set_desc(dev,
		    "Silicon Image SiI 3114 SATA Controller (CAM BMDMA)");
		return 0;
	default:
		return ENXIO;
	}
}

static int
sil_attach(device_t dev)
{
	struct sil_softc *sc = device_get_softc(dev);
	struct cam_devq *devq;
	u_int32_t syscfg;
	int i, s, error;

	bzero(sc, sizeof(*sc));
	sc->dev = dev;
	sc->devid = pci_get_device(dev);
	sc->revid = pci_get_revid(dev);
	sc->num_ports = (sc->devid == PCI_DEVICE_SIL3114) ? 4 : 2;

	/*
	 * Enforce 15-sector max_iosize workaround on early revisions (rev <
	 * 0x02)
	 * of SiI 3112 and SiI 3512 to prevent DMA FIFO corruption.
	 */
	if (sc->devid != PCI_DEVICE_SIL3114 && sc->revid < 0x02) {
		sc->max_iosize = SIL_MAX_IOSIZE_REV1;
		device_printf(dev,
	    "rev 0x%02x detected: capping max DMA I/O to 15 sectors (%u bytes)\n",
	    sc->revid, sc->max_iosize);
	} else {
		sc->max_iosize = SIL_MAX_IOSIZE_NORMAL;
	}


	/* Map BAR5 MMIO register window */
	sc->mem_rid = SIL_PCI_BAR5;
	sc->mem_res = bus_alloc_resource(dev, SYS_RES_MEMORY, &sc->mem_rid,
	0, ~0, 1, RF_ACTIVE);
	if (sc->mem_res == NULL) {
		device_printf(dev, "failed to allocate BAR5 memory resource\n");
		return ENXIO;
	}
	sc->bst = rman_get_bustag(sc->mem_res);
	sc->bsh = rman_get_bushandle(sc->mem_res);
	pci_enable_io(dev, SYS_RES_MEMORY);
	pci_enable_busmaster(dev);
	sil_dprintf(sc, 1, "attach: PCIR_COMMAND=0x%04x\n",
	    pci_read_config(dev, PCIR_COMMAND, 2));

	sil_dprintf(sc, 1, "attach: BAR5 at 0x%08lx\n",
	(unsigned long)rman_get_start(sc->mem_res));
#ifdef SIL_DEBUG
	{
		int r;
		device_t br = device_get_parent(device_get_parent(dev));
		sil_dprintf(sc, 1, "attach: bridge=%s%d cmd=0x%04x\n",
		    device_get_name(br), device_get_unit(br),
		    pci_read_config(br, PCIR_COMMAND, 2));
		for (r = 0; r < 0x90; r += 16)
			sil_dprintf(sc, 1, "pci[%02x]: %08x %08x %08x %08x\n",
			    r, pci_read_config(dev, r, 4), pci_read_config(dev,
			    r+4, 4), pci_read_config(dev, r+8, 4),
			    pci_read_config(dev, r+12, 4));
	}
#endif /* SIL_DEBUG */

	/* Allocate PCI interrupt */
	sc->irq_rid = 0;
	sc->irq_res = bus_alloc_resource(dev, SYS_RES_IRQ, &sc->irq_rid,
	0, ~0, 1, RF_SHAREABLE | RF_ACTIVE);
	if (sc->irq_res == NULL) {
		device_printf(dev, "failed to allocate IRQ resource\n");
		sil_detach(dev);
		return ENXIO;
	}

	/* Create top-level parent DMA tag */
	error = bus_dma_tag_create(
	NULL,                           /* parent */
	1,                              /* alignment */
	0,                              /* boundary */
	BUS_SPACE_MAXADDR_32BIT,        /* lowaddr */
	BUS_SPACE_MAXADDR,              /* highaddr */
	NULL, NULL,                     /* filter, filterarg */
	BUS_SPACE_MAXSIZE_32BIT,        /* maxsize */
	BUS_SPACE_UNRESTRICTED,         /* nsegments */
	BUS_SPACE_MAXSIZE_32BIT,        /* maxsegsz */
	0,                              /* flags */
	&sc->parent_dma_tag);
	if (error != 0) {
		device_printf(dev, "failed to create parent DMA tag (%d)\n",
		    error);
		sil_detach(dev);
		return error;
	}

	/* Mask IRQs & configure global controller registers */
	sil_dprintf(sc, 1, "attach: global init\n");
	sil_init_controller(sc);
	sil_dprintf(sc, 1, "attach: SYSCFG=0x%08x, probing ports\n",
	sil_gread4(sc, SIL_SYSCFG));

	/* Probe attached SATA devices; allocate PRD/DMA resources only if
	 * DMA-capable */
	for (i = 0; i < sc->num_ports; i++) {
		sil_dprintf(sc, 1, "attach: port %d: probing\n", i);
		sc->ports[i].sc = sc;
		sc->ports[i].port_num = i;
		sc->ports[i].pm = &sil_pm[i];
		callout_handle_init(&sc->ports[i].timeout_ch);

		if (sil_init_port(sc, &sc->ports[i]) == 0 &&
		    sc->ports[i].dma_capable) {
			if (sil_init_port_dma(sc, &sc->ports[i]) != 0) {
				device_printf(dev,
		    "port %d: DMA alloc failed, falling back to PIO\n", i);
				sc->ports[i].dma_capable = 0;
			}
		}
	}

	sil_dprintf(sc, 1, "attach: probing done, hooking IRQ\n");

	/* Ack IRQs accumulated during probing (writes now hit real BMDMA
	 * regs) */
	for (i = 0; i < sc->num_ports; i++)
		sil_write1(&sc->ports[i], SIL_BMDMA_STATUS,
	    SIL_BMDMA_STAT_INT | SIL_BMDMA_STAT_ERR);

	/* Register CAM interrupt handler */
	error = bus_setup_intr(dev, sc->irq_res, INTR_TYPE_CAM,
    sil_intr, sc, &sc->irq_handle);
	sil_dprintf(sc, 1, "attach: IRQ hooked (%d)\n", error);
	if (error != 0) {
		device_printf(dev,
		    "failed to setup CAM interrupt handler (%d)\n", error);
		sil_detach(dev);
		return error;
	}

	/* Unmask channel IRQs ONLY for present ports, ONLY after the IRQ hook
	 * */
	syscfg = sil_gread4(sc, SIL_SYSCFG);
	for (i = 0; i < sc->num_ports; i++)
		if (sc->ports[i].present)
			syscfg &= ~(SIL_SYSCFG_CH0_INT_MASK << i);
	sil_gwrite4(sc, SIL_SYSCFG, syscfg);
	sil_dprintf(sc, 1, "attach: SYSCFG=0x%08x (IRQ unmasked)\n", syscfg);

	/* Allocate CAM SIM queue (1 concurrent DMA command per port ->
	 * sc->num_ports) */
	devq = cam_simq_alloc(sc->num_ports);
	if (devq == NULL) {
		device_printf(dev, "failed to allocate CAM simq\n");
		sil_detach(dev);
		return ENOMEM;
	}

	sc->sim = cam_sim_alloc(sil_action, /* action */
	sil_poll,                       /* poll */
	"sil",                          /* name */
	sc,                             /* softc */
	device_get_unit(dev),           /* unit */
	1,                              /* max_dev_transactions */
	1,                              /* devq */
	devq
	);
	if (sc->sim == NULL) {
		device_printf(dev, "failed to allocate CAM sim\n");
		cam_simq_free(devq);
		sil_detach(dev);
		return ENOMEM;
	}

	s = splcam();
	if (xpt_bus_register(sc->sim, 0) != CAM_SUCCESS) {
		splx(s);
		device_printf(dev, "failed to register CAM bus\n");
		cam_sim_free(sc->sim, TRUE);
		sc->sim = NULL;
		sil_detach(dev);
		return ENXIO;
	}

	if (xpt_create_path(&sc->path, NULL, cam_sim_path(sc->sim),
	CAM_TARGET_WILDCARD, CAM_LUN_WILDCARD) != CAM_REQ_CMP) {
		xpt_bus_deregister(cam_sim_path(sc->sim));
		splx(s);
		cam_sim_free(sc->sim, TRUE);
		sc->sim = NULL;
		sil_detach(dev);
		return ENXIO;
	}
	splx(s);

	return 0;
}

static int
sil_detach(device_t dev)
{
	struct sil_softc *sc = device_get_softc(dev);
	int i, s;

	s = splcam();
	if (sc->mem_res != NULL) {
		for (i = 0; i < sc->num_ports; i++) {
			untimeout(sil_timeout, &sc->ports[i],
			    sc->ports[i].timeout_ch);
			sil_write1(&sc->ports[i], SIL_BMDMA_CMD, 0);
			bus_space_write_1(sc->bst, sc->bsh,
			    sc->ports[i].pm->bmdma2, 0);
			sil_write1(&sc->ports[i], SIL_BMDMA_STATUS,
		SIL_BMDMA_STAT_INT | SIL_BMDMA_STAT_ERR);
		}
		/* Mask all channel IRQs in SYSCFG & clear SIEN */
		sil_init_controller(sc);
	}
	if (sc->path != NULL) {
		xpt_free_path(sc->path);
		sc->path = NULL;
	}
	if (sc->sim != NULL) {
		xpt_bus_deregister(cam_sim_path(sc->sim));
		cam_sim_free(sc->sim, TRUE);
		sc->sim = NULL;
	}
	splx(s);

	if (sc->irq_handle != NULL) {
		bus_teardown_intr(dev, sc->irq_res, sc->irq_handle);
		sc->irq_handle = NULL;
	}

	for (i = 0; i < SIL_MAX_PORTS; i++) {
		if (sc->ports[i].dma_mapped && sc->ports[i].data_tag != NULL) {
			bus_dmamap_unload(sc->ports[i].data_tag,
			    sc->ports[i].data_map);
			sc->ports[i].dma_mapped = 0;
		}
		sil_free_port_dma(&sc->ports[i]);
	}

	if (sc->parent_dma_tag != NULL) {
		bus_dma_tag_destroy(sc->parent_dma_tag);
		sc->parent_dma_tag = NULL;
	}

	if (sc->irq_res != NULL) {
		bus_release_resource(dev, SYS_RES_IRQ, sc->irq_rid,
		    sc->irq_res);
		sc->irq_res = NULL;
	}

	if (sc->mem_res != NULL) {
		bus_release_resource(dev, SYS_RES_MEMORY, sc->mem_rid,
		    sc->mem_res);
		sc->mem_res = NULL;
	}

	return 0;
}

/*
 * Build PRD table and issue ATA DMA command (callback from bus_dmamap_load)
 */
static void
sil_dmamap_cb(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{
	struct sil_port *port = (struct sil_port *)arg;
	union ccb *ccb = port->active_ccb;
	u_int8_t cmd, bmdma_cmd;
	int i, prd_idx;

	if (error != 0 || nsegs == 0) {
		if (port->dma_mapped) {
			bus_dmamap_unload(port->data_tag, port->data_map);
			port->dma_mapped = 0;
		}
		port->active_ccb = NULL;
		ccb->ccb_h.status = CAM_REQ_CMP_ERR;
		xpt_done(ccb);
		return;
	}

	/* Populate SFF-8038i PRD table */
	prd_idx = 0;
	for (i = 0; i < nsegs; i++) {
		bus_addr_t addr = segs[i].ds_addr;
		bus_size_t len = segs[i].ds_len;

		while (len > 0) {
			u_int32_t chunk = (len > SIL_DMA_BOUNDARY) ?
			    SIL_DMA_BOUNDARY : (u_int32_t)len;

			if (prd_idx >= SIL_PRD_ENTRIES) {
				if (port->dma_mapped) {
					bus_dmamap_unload(port->data_tag,
					    port->data_map);
					port->dma_mapped = 0;
				}
				port->active_ccb = NULL;
				ccb->ccb_h.status = CAM_REQ_TOO_BIG;
				xpt_done(ccb);
				return;
			}

			port->prd_table[prd_idx].addr =
			    htole32((u_int32_t)addr);
			/* Byte count 0 encodes 64KB (0x10000) in SFF-8038i */
			port->prd_table[prd_idx].count =
				htole32((chunk == SIL_DMA_BOUNDARY) ? 0 :
				    chunk);

			addr += chunk;
			len -= chunk;
			prd_idx++;
		}
	}

	/* Set End-Of-Table (EOT) flag on the final PRD descriptor */
	port->prd_table[prd_idx - 1].count |= htole32(SIL_PRD_EOT);

	/* Synchronize PRD table and data buffer DMA caches */
	bus_dmamap_sync(port->prd_tag, port->prd_map, BUS_DMASYNC_PREWRITE);
	if (port->dma_mapped) {
		bus_dmamap_sync(port->data_tag, port->data_map,
	    port->dma_dir ? BUS_DMASYNC_PREWRITE : BUS_DMASYNC_PREREAD);
	}

	/* Wait for drive ready before loading taskfile */
	if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 500000) != 0) {
		if (port->dma_mapped) {
			bus_dmamap_unload(port->data_tag, port->data_map);
			port->dma_mapped = 0;
		}
		port->active_ccb = NULL;
		ccb->ccb_h.status = CAM_BUSY;
		xpt_done(ccb);
		return;
	}

	/* Stop BMDMA engine, clear status bits, and program PRD base address */
	sil_write1(port, SIL_BMDMA_CMD, 0);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2, 0);
	sil_write1(port, SIL_BMDMA_STATUS,
	SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR | SIL_BMDMA_STAT_INT);

	/* Set transfer direction (SFF-8038i WRITE bit = 1 means disk -> host
	 * RAM) */
	bmdma_cmd = port->dma_dir ? 0 : SIL_BMDMA_CMD_WRITE;
	sil_write1(port, SIL_BMDMA_CMD, bmdma_cmd);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2,
	    bmdma_cmd);
	sil_write4(port, SIL_BMDMA_PRD_TABLE, (u_int32_t)port->prd_busaddr);
	/* flush PCI posted writes */
	(void)sil_read4(port, SIL_BMDMA_PRD_TABLE);

	/* Program ATA taskfile (LBA48 or LBA28) */
	if (port->lba48 && (port->cur_lba + port->cur_sectors > 0xfffffffULL)) {
		sil_write1(port, SIL_TF_DEVICE, ATA_DEV_MASTER | ATA_DEV_LBA);
		sil_write1(port, SIL_TF_SECCNT, (port->cur_sectors >> 8) &
		    0xff);
		sil_write1(port, SIL_TF_LBALOW, (port->cur_lba >> 24) & 0xff);
		sil_write1(port, SIL_TF_LBAMID, (port->cur_lba >> 32) & 0xff);
		sil_write1(port, SIL_TF_LBAHIGH, (port->cur_lba >> 40) & 0xff);

		sil_write1(port, SIL_TF_SECCNT, port->cur_sectors & 0xff);
		sil_write1(port, SIL_TF_LBALOW, port->cur_lba & 0xff);
		sil_write1(port, SIL_TF_LBAMID, (port->cur_lba >> 8) & 0xff);
		sil_write1(port, SIL_TF_LBAHIGH, (port->cur_lba >> 16) & 0xff);

		cmd = port->dma_dir ? ATA_CMD_WRITE_DMA_EXT :
		    ATA_CMD_READ_DMA_EXT;
	} else {
		sil_write1(port, SIL_TF_DEVICE,
	    ATA_DEV_MASTER | ATA_DEV_LBA | ((port->cur_lba >> 24) & 0x0f));
		sil_write1(port, SIL_TF_SECCNT, port->cur_sectors & 0xff);
		sil_write1(port, SIL_TF_LBALOW, port->cur_lba & 0xff);
		sil_write1(port, SIL_TF_LBAMID, (port->cur_lba >> 8) & 0xff);
		sil_write1(port, SIL_TF_LBAHIGH, (port->cur_lba >> 16) & 0xff);

		cmd = port->dma_dir ? ATA_CMD_WRITE_DMA : ATA_CMD_READ_DMA;
	}

	/* Arm command timeout and start transfer */
	port->dma_active = 1;
	port->timeout_ch = timeout(sil_timeout, port, SIL_DMA_TIMEOUT_HZ);

	sil_write1(port, SIL_TF_DEVCTL, 0);
	sil_write1(port, SIL_TF_COMMAND, cmd);
	(void)sil_read1(port, SIL_TF_ALTSTATUS);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2,
	    bmdma_cmd | SIL_BMDMA_CMD_START | SIL_INTR_STEERING);
}

/*
 * Issue the next max_iosize-bounded DMA chunk for the active CCB
 */
static void
sil_issue_next_chunk(struct sil_port *port)
{
	union ccb *ccb = port->active_ccb;
	u_int32_t flags = ccb->ccb_h.flags;
	u_int16_t max_secs = port->sc->max_iosize / port->sector_size;
	u_int32_t chunk_bytes;
	int error;

	port->cur_sectors = (port->rem_sectors > max_secs) ? max_secs :
	    port->rem_sectors;
	chunk_bytes = (u_int32_t)port->cur_sectors * port->sector_size;
	port->dma_mapped = 0;

	if ((flags & CAM_SCATTER_VALID) == 0) {
		if ((flags & CAM_DATA_PHYS) == 0) {
			/* Standard kernel virtual buffer */
			port->dma_mapped = 1;
			error = bus_dmamap_load(port->data_tag, port->data_map,
		port->cur_buf, chunk_bytes, sil_dmamap_cb, port,
		    BUS_DMA_NOWAIT);
			if (error != 0 && error != EINPROGRESS) {
				port->dma_mapped = 0;
				port->active_ccb = NULL;
				ccb->ccb_h.status = CAM_REQ_CMP_ERR;
				xpt_done(ccb);
			}
		} else {
			/* Physical address buffer (e.g. crash dump / raw
			 * physical I/O) */
			bus_dma_segment_t seg;
			seg.ds_addr = (bus_addr_t)port->cur_buf;
			seg.ds_len = chunk_bytes;
			sil_dmamap_cb(port, &seg, 1, 0);
		}
	} else {
		/* Scatter/Gather list (bus_dma_segment_t *) sliced to
		 * chunk_bytes */
		bus_dma_segment_t *segs = (bus_dma_segment_t
		    *)ccb->csio.data_ptr;
		bus_dma_segment_t chunk_segs[SIL_MAX_SEGS];
		int n_chunk = 0;
		u_int32_t rem = chunk_bytes;

		while (rem > 0 && port->sg_idx < ccb->csio.sglist_cnt &&
		    n_chunk < SIL_MAX_SEGS) {
			bus_addr_t saddr = segs[port->sg_idx].ds_addr +
			    port->sg_off;
			bus_size_t slen = segs[port->sg_idx].ds_len -
			    port->sg_off;
			u_int32_t take = (slen > rem) ? rem : (u_int32_t)slen;

			if ((flags & CAM_DATA_PHYS) == 0) {
				while (take > 0 && n_chunk < SIL_MAX_SEGS) {
					vm_offset_t va = (vm_offset_t)saddr;
					u_int32_t pg_rem = PAGE_SIZE - (va &
					    PAGE_MASK);
					u_int32_t step = (take > pg_rem) ?
					    pg_rem : take;
					chunk_segs[n_chunk].ds_addr =
					    vtophys(va);
					chunk_segs[n_chunk].ds_len = step;
					n_chunk++;
					saddr += step;
					take -= step;
					port->sg_off += step;
					rem -= step;
				}
			} else {
				chunk_segs[n_chunk].ds_addr = saddr;
				chunk_segs[n_chunk].ds_len = take;
				n_chunk++;
				port->sg_off += take;
				rem -= take;
			}

			if (port->sg_off >= segs[port->sg_idx].ds_len) {
				port->sg_idx++;
				port->sg_off = 0;
			}
		}

		if (rem > 0 || n_chunk == 0) {
			port->active_ccb = NULL;
			ccb->ccb_h.status = (rem > 0) ? CAM_REQ_TOO_BIG :
			    CAM_REQ_INVALID;
			xpt_done(ccb);
			return;
		}
		sil_dmamap_cb(port, chunk_segs, n_chunk, 0);
	}
}

/*
 * Polled MMIO PIO read/write fallback (for !port->dma_capable drives).
 * Executes without touching PRD tables or bus_dma mappings.
 */
static void
sil_pio_rw(struct sil_port *port, union ccb *ccb,
    u_int64_t lba, u_int32_t count, int is_write)
{
	struct ccb_scsiio *csio = &ccb->csio;
	u_int8_t *buf = csio->data_ptr;
	u_int16_t max_secs = port->lba48 ? 65535 : 256;
	u_int8_t cmd, st;

	if (port->active_ccb != NULL) {
		ccb->ccb_h.status = CAM_REQUEUE_REQ;
		xpt_done(ccb);
		return;
	}

	if ((ccb->ccb_h.flags & (CAM_SCATTER_VALID | CAM_DATA_PHYS)) != 0) {
		ccb->ccb_h.status = CAM_REQ_INVALID;
		xpt_done(ccb);
		return;
	}

	sil_write1(port, SIL_TF_DEVCTL, ATA_D_NIEN);

	while (count > 0) {
		u_int16_t chunk = (count > max_secs) ? max_secs : count;
		u_int32_t s;

		if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 500000) !=
		    0) {
			sil_write1(port, SIL_TF_DEVCTL, 0);
			ccb->ccb_h.status = CAM_BUSY;
			xpt_done(ccb);
			return;
		}

		if (port->lba48) {
			sil_write1(port, SIL_TF_DEVICE, ATA_DEV_MASTER |
			    ATA_DEV_LBA);
			sil_write1(port, SIL_TF_SECCNT, (chunk >> 8) & 0xff);
			sil_write1(port, SIL_TF_LBALOW, (lba >> 24) & 0xff);
			sil_write1(port, SIL_TF_LBAMID, (lba >> 32) & 0xff);
			sil_write1(port, SIL_TF_LBAHIGH, (lba >> 40) & 0xff);

			sil_write1(port, SIL_TF_SECCNT, chunk & 0xff);
			sil_write1(port, SIL_TF_LBALOW, lba & 0xff);
			sil_write1(port, SIL_TF_LBAMID, (lba >> 8) & 0xff);
			sil_write1(port, SIL_TF_LBAHIGH, (lba >> 16) & 0xff);

			cmd = is_write ? ATA_CMD_WRITE_PIO_EXT :
			    ATA_CMD_READ_PIO_EXT;
		} else {
			sil_write1(port, SIL_TF_DEVICE,
		ATA_DEV_MASTER | ATA_DEV_LBA | ((lba >> 24) & 0x0f));
			sil_write1(port, SIL_TF_SECCNT, chunk & 0xff);
			sil_write1(port, SIL_TF_LBALOW, lba & 0xff);
			sil_write1(port, SIL_TF_LBAMID, (lba >> 8) & 0xff);
			sil_write1(port, SIL_TF_LBAHIGH, (lba >> 16) & 0xff);

			cmd = is_write ? ATA_CMD_WRITE_PIO : ATA_CMD_READ_PIO;
		}

		sil_write1(port, SIL_TF_COMMAND, cmd);
		DELAY(400);

		for (s = 0; s < chunk; s++) {
			int w;
			u_int16_t word;

			if (sil_wait_status(port, ATA_S_BSY, 0, 2000000) != 0) {
				sil_write1(port, SIL_TF_DEVCTL, 0);
				ccb->ccb_h.status = CAM_CMD_TIMEOUT;
				xpt_done(ccb);
				return;
			}

			st = sil_read1(port, SIL_TF_STATUS);
			if (st & (ATA_S_ERR | ATA_S_DF)) {
				sil_write1(port, SIL_TF_DEVCTL, 0);
				csio->scsi_status = SCSI_STATUS_CHECK_COND;
				ccb->ccb_h.status = CAM_SCSI_STATUS_ERROR;
				xpt_done(ccb);
				return;
			}

			if (sil_wait_status(port, ATA_S_DRQ, ATA_S_DRQ, 500000)
			    != 0) {
				sil_write1(port, SIL_TF_DEVCTL, 0);
				ccb->ccb_h.status = CAM_CMD_TIMEOUT;
				xpt_done(ccb);
				return;
			}

			if (is_write) {
				for (w = 0; w < 256; w++) {
					word = (u_int16_t)buf[w * 2] |
						((u_int16_t)buf[w * 2 + 1] <<
						    8);
					sil_write2(port, SIL_TF_DATA, word);
				}
			} else {
				for (w = 0; w < 256; w++) {
					word = sil_read2(port, SIL_TF_DATA);
					buf[w * 2]     = word & 0xff;
					buf[w * 2 + 1] = (word >> 8) & 0xff;
				}
			}

			buf += port->sector_size;
			DELAY(1);
		}

		if (sil_wait_status(port, ATA_S_BSY, 0, 2000000) != 0) {
			sil_write1(port, SIL_TF_DEVCTL, 0);
			ccb->ccb_h.status = CAM_CMD_TIMEOUT;
			xpt_done(ccb);
			return;
		}

		st = sil_read1(port, SIL_TF_STATUS);
		if (st & (ATA_S_ERR | ATA_S_DF)) {
			sil_write1(port, SIL_TF_DEVCTL, 0);
			csio->scsi_status = SCSI_STATUS_CHECK_COND;
			ccb->ccb_h.status = CAM_SCSI_STATUS_ERROR;
			xpt_done(ccb);
			return;
		}

		lba += chunk;
		count -= chunk;
	}

	sil_write1(port, SIL_TF_DEVCTL, 0);
	csio->resid = 0;
	csio->scsi_status = SCSI_STATUS_OK;
	ccb->ccb_h.status = CAM_REQ_CMP;
	xpt_done(ccb);
}

/*
 * Initiate bus master DMA read/write
 */
static void
sil_start_dma_rw(struct sil_port *port, union ccb *ccb,
    u_int64_t lba, u_int32_t count, int is_write)
{
	if (port->active_ccb != NULL) {
		ccb->ccb_h.status = CAM_REQUEUE_REQ;
		xpt_done(ccb);
		return;
	}

	port->active_ccb = ccb;
	port->dma_dir = is_write;
	port->cur_lba = lba;
	port->rem_sectors = count;
	port->cur_buf = ccb->csio.data_ptr;
	port->sg_idx = 0;
	port->sg_off = 0;

	sil_issue_next_chunk(port);
}

/*
 * Complete active bus master DMA transfer and return CCB to CAM
 */
static void
sil_finish_dma(struct sil_port *port, int status_err)
{
	union ccb *ccb = port->active_ccb;
	u_int8_t bmdma_stat, ata_stat;

	if (ccb == NULL)
		return;

	untimeout(sil_timeout, port, port->timeout_ch);
	bmdma_stat = bus_space_read_1(port->sc->bst, port->sc->bsh,
	port->pm->bmdma2 + 2);
	if (!status_err) {
		int spin = 1000;
		while ((bmdma_stat & SIL_BMDMA_STAT_ACT) && --spin > 0) {
			DELAY(1);
			bmdma_stat = bus_space_read_1(port->sc->bst,
			    port->sc->bsh,
		port->pm->bmdma2 + 2);
		}
	}

	/* Stop BMDMA engine and acknowledge interrupt/error bits */
	sil_write1(port, SIL_BMDMA_CMD, 0);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2, 0);
	bus_space_write_1(port->sc->bst, port->sc->bsh, port->pm->bmdma2 + 2,
	SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR | SIL_BMDMA_STAT_INT);
	sil_write1(port, SIL_BMDMA_STATUS,
	SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR | SIL_BMDMA_STAT_INT);

	/* Read ATA status register to clear device IRQ */
	ata_stat = sil_read1(port, SIL_TF_STATUS);

	/* Post-DMA sync and unload data map */
	bus_dmamap_sync(port->prd_tag, port->prd_map, BUS_DMASYNC_POSTWRITE);
	if (port->dma_mapped) {
		bus_dmamap_sync(port->data_tag, port->data_map,
	    port->dma_dir ? BUS_DMASYNC_POSTWRITE : BUS_DMASYNC_POSTREAD);
		bus_dmamap_unload(port->data_tag, port->data_map);
		port->dma_mapped = 0;
	}

	port->dma_active = 0;

	if (status_err || (bmdma_stat & SIL_BMDMA_STAT_ERR) ||
	(ata_stat & (ATA_S_ERR | ATA_S_DF))) {
		port->active_ccb = NULL;
		ccb->csio.scsi_status = SCSI_STATUS_CHECK_COND;
		ccb->ccb_h.status = status_err ? CAM_CMD_TIMEOUT :
		    CAM_SCSI_STATUS_ERROR;
		xpt_done(ccb);
		return;
	}

	/* Advance to next chunk if request exceeded max_iosize (e.g. rev <
	 * 0x02) */
	port->cur_lba += port->cur_sectors;
	port->rem_sectors -= port->cur_sectors;
	port->cur_buf += (u_int32_t)port->cur_sectors * port->sector_size;

	if (port->rem_sectors > 0) {
		sil_issue_next_chunk(port);
		return;
	}

	port->active_ccb = NULL;
	ccb->csio.resid = 0;
	ccb->csio.scsi_status = SCSI_STATUS_OK;
	ccb->ccb_h.status = CAM_REQ_CMP;
	xpt_done(ccb);
}


/*
 * Hardware interrupt handler (INTR_TYPE_CAM)
 */
static void
sil_intr(void *arg)
{
	struct sil_softc *sc = (struct sil_softc *)arg;
	struct sil_port *port;
	u_int8_t bmdma_stat;
	int i;

	for (i = 0; i < sc->num_ports; i++) {
		port = &sc->ports[i];

		/*
		 * Ack on ANY port, present or not: a non-present port can
		 * still raise channel IRQs (hotplug/PHY events). Skipping it
		 * leaves the level-triggered line asserted -- IRQ storm.
		 */
		bmdma_stat = bus_space_read_1(sc->bst, sc->bsh,
		    port->pm->bmdma2 + 2);
		if (bmdma_stat & (SIL_BMDMA_STAT_INT | SIL_BMDMA_STAT_ERR)) {
			if (port->dma_active) {
				if ((bmdma_stat & SIL_BMDMA_STAT_ACT) &&
		    !(bmdma_stat & SIL_BMDMA_STAT_ERR))
					continue;
				sil_finish_dma(port,
		    (bmdma_stat & SIL_BMDMA_STAT_ERR) ? 1 : 0);
			} else {
				port->spurious_acks++;
				if (port->spurious_acks <= 3 ||
		    (port->spurious_acks % 100000) == 0)
					sil_dprintf(sc, 1,
			"port %d: IRQ acked outside DMA (#%lu, stat=0x%02x)\n",
			port->port_num, port->spurious_acks, bmdma_stat);
				bus_space_write_1(sc->bst, sc->bsh,
				    port->pm->bmdma2 + 2,
		    SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR |
		        SIL_BMDMA_STAT_INT);
				sil_write1(port, SIL_BMDMA_STATUS,
		    SIL_BMDMA_STAT_DRV0 | SIL_BMDMA_STAT_ERR |
		        SIL_BMDMA_STAT_INT);
				(void)sil_read1(port, SIL_TF_STATUS);
			}
		}
	}
}

/*
 * Command watchdog timeout handler
 */
static void
sil_timeout(void *arg)
{
	struct sil_port *port = (struct sil_port *)arg;
	int s;

	s = splcam();
	if (port->active_ccb != NULL) {
		device_printf(port->sc->dev,
	    "port %d: DMA timeout (BMDMA=0x%02x, ALTSTAT=0x%02x, "
	    "B08=0x%08x, B0C=0x%08x, B18=0x%08x, B44=0x%08x, B48=0x%08x, "
	    "BF4=0x%08x, B1CC=0x%08x, PCI08=0x%08x)\n",
	    port->port_num,
	    sil_read1(port, SIL_BMDMA_STATUS),
	    sil_read1(port, SIL_TF_ALTSTATUS),
	    sil_gread4(port->sc, 0x08),
	    sil_gread4(port->sc, 0x0c),
	    sil_gread4(port->sc, 0x18),
	    sil_gread4(port->sc, 0x44),
	    sil_gread4(port->sc, 0x48),
	    sil_gread4(port->sc, 0xf4),
	    sil_gread4(port->sc, 0x1cc),
	    pci_read_config(port->sc->dev, 0x08, 4));
		sil_finish_dma(port, 1);
	}
	splx(s);
}

/*
 * Flush write cache
 */
static int
sil_flush_cache(struct sil_port *port)
{
	u_int8_t st;

	if (sil_wait_status(port, ATA_S_BSY | ATA_S_DRQ, 0, 1000000) != 0)
		return ETIMEDOUT;

	sil_write1(port, SIL_TF_DEVCTL, ATA_D_NIEN);
	sil_write1(port, SIL_TF_DEVICE, ATA_DEV_MASTER | ATA_DEV_LBA);
	sil_write1(port, SIL_TF_COMMAND,
	port->lba48 ? ATA_CMD_FLUSH_CACHE_EXT : ATA_CMD_FLUSH_CACHE);

	if (sil_wait_status(port, ATA_S_BSY, 0, 30000000) != 0) {
		sil_write1(port, SIL_TF_DEVCTL, 0);
		return ETIMEDOUT;
	}

	st = sil_read1(port, SIL_TF_STATUS);
	sil_write1(port, SIL_TF_DEVCTL, 0);

	return (st & (ATA_S_ERR | ATA_S_DF)) ? EIO : 0;
}

/*
 * CAM SIM action entry point
 */
static void
sil_action(struct cam_sim *sim, union ccb *ccb)
{
	struct sil_softc *sc = (struct sil_softc *)cam_sim_softc(sim);
	target_id_t target = ccb->ccb_h.target_id;
	lun_id_t lun = ccb->ccb_h.target_lun;
	struct sil_port *port = NULL;

	sil_dprintf(sc, 2, "action: func 0x%04x target %u\n",
	ccb->ccb_h.func_code, target);

	if (target < sc->num_ports)
		port = &sc->ports[target];

	switch (ccb->ccb_h.func_code) {
	case XPT_SCSI_IO: {
		struct ccb_scsiio *csio = &ccb->csio;
		u_int8_t *cdb = (ccb->ccb_h.flags & CAM_CDB_POINTER) ?
			csio->cdb_io.cdb_ptr : csio->cdb_io.cdb_bytes;

		if (port == NULL || !port->present || lun != 0) {
			ccb->ccb_h.status = CAM_TID_INVALID;
			xpt_done(ccb);
			return;
		}

		switch (cdb[0]) {
		case TEST_UNIT_READY:
			csio->scsi_status = SCSI_STATUS_OK;
			ccb->ccb_h.status = CAM_REQ_CMP;
			xpt_done(ccb);
			break;

		case INQUIRY: {
			struct scsi_inquiry_data *inq;

			if (cdb[1] & SI_EVPD) {
				csio->scsi_status = SCSI_STATUS_CHECK_COND;
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}

			inq = (struct scsi_inquiry_data *)csio->data_ptr;
			bzero(inq, sizeof(*inq));
			inq->device = T_DIRECT | (SID_QUAL_LU_CONNECTED << 5);
			inq->version = port->scsi_rev;
			inq->response_format = 2;
			inq->additional_length = 31;
			inq->flags = port->inq_flags;

			{
				const char *sp = index(port->model, ' ');
				size_t vlen = (sp != NULL) ? (size_t)(sp -
				    port->model) : 0;

				bcopy("        ", inq->vendor, 8);
				bcopy("                ", inq->product, 16);
				if (vlen >= 2 && vlen <= 8 && sp[1] != '\0') {
					const char *prod = sp + 1;
					while (*prod == ' ')
						prod++;
					bcopy(port->model, inq->vendor, vlen);
					bcopy(prod, inq->product,
					    min(strlen(prod), 16));
				} else {
					bcopy("ATA     ", inq->vendor, 8);
					bcopy(port->model, inq->product,
					    min(strlen(port->model), 16));
				}
			}
			bcopy("    ", inq->revision, 4);
			bcopy(port->firmware, inq->revision,
		min(strlen(port->firmware), 4));

			csio->resid = csio->dxfer_len -
				min(csio->dxfer_len, sizeof(*inq));
			csio->scsi_status = SCSI_STATUS_OK;
			ccb->ccb_h.status = CAM_REQ_CMP;
			xpt_done(ccb);
			break;
		}

		case READ_CAPACITY: {
			struct scsi_read_capacity_data *rcap;
			u_int32_t max_lba;

			rcap = (struct scsi_read_capacity_data *)csio->data_ptr;
			max_lba = (port->sectors > 0xffffffffULL) ?
				0xffffffffU : (u_int32_t)(port->sectors - 1);

			scsi_ulto4b(max_lba, rcap->addr);
			scsi_ulto4b(port->sector_size, rcap->length);

			csio->resid = 0;
			csio->scsi_status = SCSI_STATUS_OK;
			ccb->ccb_h.status = CAM_REQ_CMP;
			xpt_done(ccb);
			break;
		}

		case SERVICE_ACTION_IN: {
			if ((cdb[1] & 0x1f) != SRC16_READ_CAPACITY ||
		csio->dxfer_len < 12) {
				csio->scsi_status = SCSI_STATUS_CHECK_COND;
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}
			bzero(csio->data_ptr, csio->dxfer_len);
			sil_scsi_u64to8b(port->sectors - 1, csio->data_ptr);
			scsi_ulto4b(port->sector_size, csio->data_ptr + 8);

			csio->resid = (csio->dxfer_len > 12) ? (csio->dxfer_len
			    - 12) : 0;
			csio->scsi_status = SCSI_STATUS_OK;
			ccb->ccb_h.status = CAM_REQ_CMP;
			xpt_done(ccb);
			break;
		}

		case REQUEST_SENSE: {
			struct scsi_sense_data *sense;

			sense = (struct scsi_sense_data *)csio->data_ptr;
			bzero(sense, sizeof(*sense));
			sense->error_code = SSD_CURRENT_ERROR;
			sense->flags = SSD_KEY_NO_SENSE;

			csio->resid = 0;
			csio->scsi_status = SCSI_STATUS_OK;
			ccb->ccb_h.status = CAM_REQ_CMP;
			xpt_done(ccb);
			break;
		}

		case SYNCHRONIZE_CACHE:
			if (sil_flush_cache(port) == 0) {
				csio->scsi_status = SCSI_STATUS_OK;
				ccb->ccb_h.status = CAM_REQ_CMP;
			} else {
				csio->scsi_status = SCSI_STATUS_CHECK_COND;
				ccb->ccb_h.status = CAM_SCSI_STATUS_ERROR;
			}
			xpt_done(ccb);
			break;

		case READ_6:
		case WRITE_6: {
			u_int32_t lba = scsi_3btoul(&cdb[1]) & 0x1fffff;
			u_int16_t count = (cdb[4] == 0) ? 256 : cdb[4];
			int is_write = (cdb[0] == WRITE_6);

			if ((u_int64_t)lba + count > port->sectors) {
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}
			if (!port->dma_capable)
				sil_pio_rw(port, ccb, lba, count, is_write);
			else
				sil_start_dma_rw(port, ccb, lba, count,
				    is_write);
			break;
		}

		case READ_10:
		case WRITE_10: {
			u_int32_t lba = scsi_4btoul(&cdb[2]);
			u_int16_t count = scsi_2btoul(&cdb[7]);
			int is_write = (cdb[0] == WRITE_10);

			if (count == 0) {
				csio->scsi_status = SCSI_STATUS_OK;
				ccb->ccb_h.status = CAM_REQ_CMP;
				xpt_done(ccb);
				return;
			}
			if ((u_int64_t)lba + count > port->sectors) {
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}
			if (!port->dma_capable)
				sil_pio_rw(port, ccb, lba, count, is_write);
			else
				sil_start_dma_rw(port, ccb, lba, count,
				    is_write);
			break;
		}

		case READ_12:
		case WRITE_12: {
			u_int64_t lba = scsi_4btoul(&cdb[2]);
			u_int32_t count = scsi_4btoul(&cdb[6]);
			int is_write = (cdb[0] == WRITE_12);

			if (count == 0) {
				csio->scsi_status = SCSI_STATUS_OK;
				ccb->ccb_h.status = CAM_REQ_CMP;
				xpt_done(ccb);
				return;
			}
			if (lba + count > port->sectors) {
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}
			if (!port->dma_capable)
				sil_pio_rw(port, ccb, lba, count, is_write);
			else
				sil_start_dma_rw(port, ccb, lba, count,
				    is_write);
			break;
		}

		case READ_16:
		case WRITE_16: {
			u_int64_t lba = sil_scsi_8btou64(&cdb[2]);
			u_int32_t count = scsi_4btoul(&cdb[10]);
			int is_write = (cdb[0] == WRITE_16);

			if (count == 0) {
				csio->scsi_status = SCSI_STATUS_OK;
				ccb->ccb_h.status = CAM_REQ_CMP;
				xpt_done(ccb);
				return;
			}
			if (lba > port->sectors || count > (port->sectors -
			    lba)) {
				ccb->ccb_h.status = CAM_REQ_INVALID;
				xpt_done(ccb);
				return;
			}
			if (!port->dma_capable)
				sil_pio_rw(port, ccb, lba, count, is_write);
			else
				sil_start_dma_rw(port, ccb, lba, count,
				    is_write);
			break;
		}

		default:
			csio->scsi_status = SCSI_STATUS_CHECK_COND;
			ccb->ccb_h.status = CAM_REQ_INVALID;
			xpt_done(ccb);
			break;
		}
		break;
	}

	case XPT_PATH_INQ: {
		struct ccb_pathinq *cpi = &ccb->cpi;

		cpi->version_num = 1;
		cpi->hba_inquiry = PI_SDTR_ABLE | PI_WIDE_16;
		cpi->target_sprt = 0;
		cpi->hba_misc = PIM_NOBUSRESET;
		cpi->hba_eng_cnt = 0;
		cpi->max_target = sc->num_ports - 1;
		cpi->max_lun = 0;
		cpi->initiator_id = sc->num_ports;
		cpi->bus_id = cam_sim_bus(sim);
		cpi->base_transfer_speed = 150000; /* SATA 1.5 Gbps */
		strncpy(cpi->sim_vid, "FreeBSD", SIM_IDLEN);
		strncpy(cpi->hba_vid, "SilImage", HBA_IDLEN);
		strncpy(cpi->dev_name, cam_sim_name(sim), DEV_IDLEN);
		cpi->unit_number = cam_sim_unit(sim);
		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;
	}

	case XPT_CALC_GEOMETRY: {
		struct ccb_calc_geometry *ccg = &ccb->ccg;
		u_int32_t size_mb = ccg->volume_size / ((1024 * 1024) /
		    ccg->block_size);

		if (size_mb > 1024) {
			ccg->heads = 255;
			ccg->secs_per_track = 63;
		} else {
			ccg->heads = 64;
			ccg->secs_per_track = 32;
		}
		ccg->cylinders = ccg->volume_size / (ccg->heads *
		    ccg->secs_per_track);
		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;
	}

	case XPT_RESET_BUS: {
		u_int32_t syscfg;
		int i;
		sil_init_controller(sc);
		for (i = 0; i < sc->num_ports; i++) {
			if (sc->ports[i].present)
				(void)sil_init_port(sc, &sc->ports[i]);
		}
		/* init_controller re-masked IRQs -- unmask present ports
		 * again */
		syscfg = sil_gread4(sc, SIL_SYSCFG);
		for (i = 0; i < sc->num_ports; i++)
			if (sc->ports[i].present)
				syscfg &= ~(SIL_SYSCFG_CH0_INT_MASK << i);
		sil_gwrite4(sc, SIL_SYSCFG, syscfg);
		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;
	}

	case XPT_RESET_DEV:
		if (port != NULL && port->present)
			(void)sil_init_port(sc, port);
		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;

	case XPT_GET_TRAN_SETTINGS: {
		struct ccb_trans_settings *cts = &ccb->cts;

		if (port == NULL || !port->present) {
			ccb->ccb_h.status = CAM_TID_INVALID;
			xpt_done(ccb);
			break;
		}

		cts->flags = CCB_TRANS_DISC_ENB;
		cts->valid = CCB_TRANS_SYNC_RATE_VALID |
		    CCB_TRANS_SYNC_OFFSET_VALID |
					CCB_TRANS_BUS_WIDTH_VALID |
					    CCB_TRANS_DISC_VALID;
		cts->bus_width = port->bus_width;
		cts->sync_period = port->sync_period;
		cts->sync_offset = port->sync_offset;

		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;
	}

	case XPT_SET_TRAN_SETTINGS:
		if (port == NULL || !port->present) {
			ccb->ccb_h.status = CAM_TID_INVALID;
			xpt_done(ccb);
			break;
		}
		ccb->ccb_h.status = CAM_REQ_CMP;
		xpt_done(ccb);
		break;

	default:
		ccb->ccb_h.status = CAM_PROVIDE_FAIL;
		xpt_done(ccb);
		break;
	}
}

/*
 * CAM SIM poll entry point (used during crash dumps / polled I/O)
 */
static void
sil_poll(struct cam_sim *sim)
{
	sil_intr(cam_sim_softc(sim));
}

static device_method_t sil_methods[] = {
	DEVMETHOD(device_probe,     sil_probe),
	DEVMETHOD(device_attach,    sil_attach),
	DEVMETHOD(device_detach,    sil_detach),
	{ 0, 0 }
};

static driver_t sil_driver = {
	"sil",
	sil_methods,
	sizeof(struct sil_softc),
};

static devclass_t sil_devclass;

DRIVER_MODULE(sil, pci, sil_driver, sil_devclass, 0, 0);
MODULE_DEPEND(sil, cam, 1, 1, 1);
