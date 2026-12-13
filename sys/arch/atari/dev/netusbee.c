/*	$NetBSD$	*/

/*
 * Copyright (c) 2026 Michal Pavlis.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * NetUSBee cartridge front-end for the Philips ISP1160 USB host controller.
 * The cartridge aliases its registers onto ROM-port address lines.  The
 * EtherNEC driver owns and shares the underlying ROM4/ROM3 mappings.
 */

#include <sys/cdefs.h>
__KERNEL_RCSID(0, "$NetBSD$");

#include <sys/param.h>
#include <sys/device.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/errno.h>
#include <sys/kmem.h>
#include <sys/mutex.h>
#include <sys/queue.h>
#include <sys/time.h>

#include <atari/dev/netusbeevar.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include <dev/usb/usbroothub.h>
#include <dev/usb/usbhist.h>

#ifdef USB_DEBUG
#define NETUSBEE_HIST(level, fmt, a, b, c, d) \
	USBHIST_LOGN(usbdebug, level, "netusbee: " fmt, a, b, c, d)
#else
#define NETUSBEE_HIST(level, fmt, a, b, c, d) do { } while (0)
#endif

#define NETUSBEE_DATA_READ	0x8000
#define NETUSBEE_MSB_DATA	0x8000
#define NETUSBEE_MSB_CMD	0xc000
#define NETUSBEE_WRITE_BIT	0x80
#define NETUSBEE_HCCHIPID	0x27
#define NETUSBEE_ID_MASK	0xff00
#define NETUSBEE_ID_MAGIC	0x6100

#define ISP_HCCONTROL		0x01
#define ISP_HCCMDSTAT		0x02
#define ISP_HCINTSTAT		0x03
#define ISP_HCINTENB		0x04
#define ISP_HCRHDESCA		0x12
#define ISP_HCRHDESCB		0x13
#define ISP_HCRHSTATUS		0x14
#define ISP_HCRHPORT1		0x15
#define ISP_HCRHPORT2		0x16
#define ISP_HCFMINTVL		0x0d
#define ISP_HCXFERCTR		0x22
#define ISP_HCUPINT		0x24
#define ISP_HCUPINT_AIIEOT	0x0004
#define ISP_HCBUFSTAT		0x2c
#define ISP_HCBUF_ATL_FULL	0x0004
#define ISP_HCBUF_ATL_DONE	0x0020
#define ISP_HCATLBUFLEN		0x2b
#define ISP_HCITLBUFLEN		0x2a
#define ISP_HCATLPORT		0x41
#define ISP_WRITE		0x80

#define ISP_PTD_CC_MASK		0xf000
#define ISP_PTD_ACTIVE		0x0800
#define ISP_PTD_TOGGLE		0x0400
#define ISP_PTD_COUNT_MASK	0x03ff
#define ISP_PTD_LAST		0x0800
#define ISP_PTD_MPS_MASK	0x03ff
#define ISP_PTD_SPEED_LOW	0x0400
#define ISP_PTD_EP_SHIFT	12
#define ISP_PTD_DIR_OUT		0x0400
#define ISP_PTD_DIR_IN		0x0800
#define ISP_PTD_INTERRUPT	0x2000
#define ISP_PTD_CC_NOERROR	0
#define ISP_PTD_CC_STALL	4
#define ISP_PTD_CC_NORESPONSE	5
#define ISP_PTD_CC_UNDERRUN	9
#define ISP_PTD_CC_NOTACCESSED	15
#define ISP_HCSWRES		0x29
#define ISP_HCSWRES_MAGIC	0x00f6
#define ISP_HCHWCFG		0x20
#define ISP_HCHWCFG_DBWIDTH_MASK	0x0018
#define ISP_HCHWCFG_DBWIDTH_16	0x0008
#define ISP_HCHWCFG_15K		0x1000

#define ISP_RH_NDP_MASK		0x00000003U
#define ISP_RH_NPS		0x00000200U
#define ISP_RH_NOCP		0x00001000U
#define ISP_RH_PORT_CCS		0x00000001U
#define ISP_RH_PORT_PES		0x00000002U
#define ISP_RH_PORT_PSS		0x00000004U
#define ISP_RH_PORT_POCI	0x00000008U
#define ISP_RH_PORT_PRS		0x00000010U
#define ISP_RH_PORT_PPS		0x00000100U
#define ISP_RH_PORT_LSDA	0x00000200U
#define ISP_RH_PORT_CSC		0x00010000U
#define ISP_RH_PORT_PESC	0x00020000U
#define ISP_RH_PORT_PSSC	0x00040000U
#define ISP_RH_PORT_OCIC	0x00080000U
#define ISP_RH_PORT_PRSC	0x00100000U
#define ISP_RH_PORT_CHANGE	0x001f0000U

struct netusbee_softc {
	device_t sc_dev;
	bus_space_tag_t sc_iot;
	bus_space_handle_t sc_readh;
	bus_space_handle_t sc_writeh;
	struct usbd_bus sc_bus;
	kmutex_t sc_lock;
	struct callout sc_poll_callout;
	struct usbd_xfer *sc_intrxfer;
	device_t sc_usbdev;
	uint32_t sc_last_ports[2];
	bool sc_dying;
	bool sc_busy;
	bool sc_intr_pending;
};

static int netusbee_match(device_t, cfdata_t, void *);
static void netusbee_attach(device_t, device_t, void *);
static int netusbee_rhctrl(struct usbd_bus *, usb_device_request_t *, void *,
	int);
static void netusbee_poll(struct usbd_bus *);
static void netusbee_poll_callout(void *);
static void netusbee_softintr(void *);
static usbd_status netusbee_open(struct usbd_pipe *);
static struct usbd_xfer *netusbee_allocx(struct usbd_bus *, unsigned int);
static void netusbee_freex(struct usbd_bus *, struct usbd_xfer *);
static void netusbee_abortx(struct usbd_xfer *);
static void netusbee_abort(struct usbd_xfer *);
static bool netusbee_dying(struct usbd_bus *);
static void netusbee_getlock(struct usbd_bus *, kmutex_t **);
static usbd_status netusbee_intr_transfer(struct usbd_xfer *);
static usbd_status netusbee_intr_start(struct usbd_xfer *);
static void netusbee_intr_abort(struct usbd_xfer *);
static void netusbee_intr_close(struct usbd_pipe *);
static void netusbee_intr_done(struct usbd_xfer *);
static void netusbee_noop(struct usbd_pipe *);
static void netusbee_clear_toggle(struct usbd_pipe *);
static void netusbee_xfer_done(struct usbd_xfer *);
static usbd_status netusbee_data_transfer(struct usbd_xfer *);
static usbd_status netusbee_ctrl_transfer(struct usbd_xfer *);
static usbd_status netusbee_transfer_start(struct usbd_xfer *);
static usbd_status netusbee_packet(struct netusbee_softc *, struct usbd_xfer *,
	uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, void *, uint16_t, uint16_t *,
	uint16_t *);
static usbd_status netusbee_control_packet(struct netusbee_softc *,
	struct usbd_xfer *, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t,
	void *, uint16_t, uint16_t *);
static int netusbee_fifo_write(struct netusbee_softc *, const void *, size_t);
static int netusbee_fifo_read(struct netusbee_softc *, void *, size_t, size_t);
static uint16_t netusbee_read_reg(struct netusbee_softc *, uint8_t);
static void netusbee_write_reg(struct netusbee_softc *, uint8_t, uint16_t);
static uint32_t netusbee_read_reg32(struct netusbee_softc *, uint8_t);
static void netusbee_write_reg32(struct netusbee_softc *, uint8_t, uint32_t);
static int netusbee_init_hw(struct netusbee_softc *);

static const struct usbd_bus_methods netusbee_bus_methods = {
	.ubm_open = netusbee_open,
	.ubm_softint = netusbee_softintr,
	.ubm_dopoll = netusbee_poll,
	.ubm_allocx = netusbee_allocx,
	.ubm_freex = netusbee_freex,
	.ubm_abortx = netusbee_abortx,
	.ubm_dying = netusbee_dying,
	.ubm_getlock = netusbee_getlock,
	.ubm_rhctrl = netusbee_rhctrl,
};

static const struct usbd_pipe_methods netusbee_ctrl_methods = {
	.upm_transfer = netusbee_ctrl_transfer,
	.upm_start = netusbee_transfer_start,
	.upm_abort = netusbee_abort,
	.upm_close = netusbee_noop,
	.upm_cleartoggle = netusbee_noop,
	.upm_done = netusbee_xfer_done,
};

static const struct usbd_pipe_methods netusbee_data_methods = {
	.upm_transfer = netusbee_data_transfer,
	.upm_start = netusbee_transfer_start,
	.upm_abort = netusbee_abort,
	.upm_close = netusbee_noop,
	.upm_cleartoggle = netusbee_clear_toggle,
	.upm_done = netusbee_xfer_done,
};

static const struct usbd_pipe_methods netusbee_intr_methods = {
	.upm_transfer = netusbee_intr_transfer,
	.upm_start = netusbee_intr_start,
	.upm_abort = netusbee_intr_abort,
	.upm_close = netusbee_intr_close,
	.upm_cleartoggle = netusbee_noop,
	.upm_done = netusbee_intr_done,
};

CFATTACH_DECL_NEW(netusbee, sizeof(struct netusbee_softc),
	 netusbee_match, netusbee_attach, NULL, NULL);

static void
netusbee_command(struct netusbee_softc *sc, uint8_t command)
{
	volatile uint16_t *p;

	/* ROM4 address bits select the low command byte. */
	p = (volatile uint16_t *)(sc->sc_readh + ((bus_addr_t)command << 1));
	(void)*p;
	/* ROM3 address selects the command high byte (zero). */
	p = (volatile uint16_t *)(sc->sc_writeh + NETUSBEE_MSB_CMD);
	(void)*p;
	delay(1);
}

static uint16_t
netusbee_read_data(struct netusbee_softc *sc)
{
	volatile uint16_t *p;

	p = (volatile uint16_t *)(sc->sc_readh + NETUSBEE_DATA_READ);
	{
		uint16_t value = *p;
		delay(1);
		return value;
	}
}

static void
netusbee_write_data(struct netusbee_softc *sc, uint16_t value)
{
	volatile uint16_t *p;

	/* The NetUSBee bus presents each byte through a separate address cycle. */
	p = (volatile uint16_t *)(sc->sc_readh + ((value & 0x00ff) << 1));
	(void)*p;
	p = (volatile uint16_t *)(sc->sc_writeh + NETUSBEE_MSB_DATA +
	    (((value >> 8) & 0x00ff) << 1));
	(void)*p;
	delay(1);
}

static uint16_t
netusbee_read_reg(struct netusbee_softc *sc, uint8_t reg)
{
	uint16_t value;
	int s;

	/* Serialize the complete ROM-port command/data cycle with EtherNEC. */
	s = splnet();
	netusbee_command(sc, reg);
	value = netusbee_read_data(sc);
	splx(s);
	return value;
}

static uint32_t
netusbee_read_reg32(struct netusbee_softc *sc, uint8_t reg)
{
	uint32_t lo, hi;
	int s;

	s = splnet();
	netusbee_command(sc, reg);
	lo = netusbee_read_data(sc);
	hi = netusbee_read_data(sc);
	splx(s);
	return lo | (hi << 16);
}

static void
netusbee_write_reg(struct netusbee_softc *sc, uint8_t reg, uint16_t value)
{
	int s;

	s = splnet();
	netusbee_command(sc, reg | NETUSBEE_WRITE_BIT);
	netusbee_write_data(sc, value);
	splx(s);
}

static void
netusbee_write_reg32(struct netusbee_softc *sc, uint8_t reg, uint32_t value)
{
	int s;

	s = splnet();
	netusbee_command(sc, reg | NETUSBEE_WRITE_BIT);
	netusbee_write_data(sc, value & 0xffff);
	netusbee_write_data(sc, value >> 16);
	splx(s);
}

static int
netusbee_init_hw(struct netusbee_softc *sc)
{
	uint16_t hwcfg;
	int retry;

	/* Disable both interrupt layers; this front-end polls the ROM-port. */
	netusbee_write_reg(sc, 0x24, 0xffff);
	netusbee_write_reg(sc, 0x25, 0);
	netusbee_write_reg32(sc, ISP_HCINTENB, 0);
	netusbee_write_reg(sc, ISP_HCSWRES, ISP_HCSWRES_MAGIC);
	netusbee_write_reg32(sc, ISP_HCCMDSTAT, 1);
	for (retry = 0; retry < 10; retry++) {
		delay(1000);
		if ((netusbee_read_reg32(sc, ISP_HCCMDSTAT) & 1) == 0)
			break;
	}
	if (retry == 10)
		return ETIMEDOUT;

	/* Hold the host controller in USB reset while its clock settles. */
	netusbee_write_reg32(sc, ISP_HCCONTROL, 0);
	delay(250000);
	netusbee_write_reg(sc, ISP_HCITLBUFLEN, 0);
	netusbee_write_reg(sc, ISP_HCATLBUFLEN, 4094);
	hwcfg = netusbee_read_reg(sc, ISP_HCHWCFG);
	hwcfg &= ~ISP_HCHWCFG_DBWIDTH_MASK;
	hwcfg |= ISP_HCHWCFG_DBWIDTH_16 | ISP_HCHWCFG_15K;
	netusbee_write_reg(sc, ISP_HCHWCFG, hwcfg);
	netusbee_write_reg32(sc, ISP_HCRHDESCA,
	    (25U << 24) | ISP_RH_NPS | ISP_RH_NOCP | 2);
	netusbee_write_reg32(sc, ISP_HCRHDESCB, 0x00030000U);
	netusbee_write_reg32(sc, ISP_HCRHSTATUS, 0);
	netusbee_write_reg32(sc, ISP_HCFMINTVL, 0x27782edfU);
	netusbee_write_reg32(sc, ISP_HCINTSTAT, 0xffffffffU);
	netusbee_write_reg32(sc, ISP_HCCONTROL, 2U << 6);
	/* Clear stale connection-change bits without enabling either port. */
	netusbee_write_reg32(sc, ISP_HCRHPORT1, ISP_RH_PORT_CSC);
	netusbee_write_reg32(sc, ISP_HCRHPORT2, ISP_RH_PORT_CSC);
	return 0;
}

static int
netusbee_match(device_t parent, cfdata_t cf, void *aux)
{
	struct netusbee_attach_args *na = aux;
	struct netusbee_softc sc;
	uint16_t id;

	if (device_is_a(parent, "ne") == 0 || na == NULL)
		return 0;

	memset(&sc, 0, sizeof(sc));
	sc.sc_iot = na->na_iot;
	sc.sc_readh = na->na_readh;
	sc.sc_writeh = na->na_writeh;
	id = netusbee_read_reg(&sc, NETUSBEE_HCCHIPID);

	return (id & NETUSBEE_ID_MASK) == NETUSBEE_ID_MAGIC ? 1 : 0;
}

static void
netusbee_attach(device_t parent, device_t self, void *aux)
{
	struct netusbee_softc *sc = device_private(self);
	struct netusbee_attach_args *na = aux;
	uint16_t id;

	sc->sc_dev = self;
	sc->sc_iot = na->na_iot;
	sc->sc_readh = na->na_readh;
	sc->sc_writeh = na->na_writeh;
	id = netusbee_read_reg(sc, NETUSBEE_HCCHIPID);

	aprint_normal(": NetUSBee ISP1160 USB host controller (chip id 0x%04x)\n",
	    id);

	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_SOFTUSB);
	callout_init(&sc->sc_poll_callout, CALLOUT_MPSAFE);
	sc->sc_bus.ub_hcpriv = sc;
	sc->sc_bus.ub_methods = &netusbee_bus_methods;
	sc->sc_bus.ub_pipesize = sizeof(struct usbd_pipe);
	sc->sc_bus.ub_revision = USBREV_1_1;
	sc->sc_bus.ub_hctype = USBHCTYPE_OHCI;
	sc->sc_bus.ub_usedma = false;

	/* Reset the ISP1160 and expose the two physical ports as a root hub. */
	if (netusbee_init_hw(sc) != 0) {
		aprint_error_dev(self, "ISP1160 reset timed out\n");
		return;
	}

	sc->sc_usbdev = config_found(self, &sc->sc_bus, usbctlprint,
	    CFARGS_NONE);
	if (sc->sc_usbdev == NULL)
		aprint_error_dev(self, "could not attach USB bus\n");
	else {
		aprint_normal_dev(self,
		    "USB 1.1 root hub attached; transfer engine initialized\n");
		callout_reset(&sc->sc_poll_callout, hz / 10,
		    netusbee_poll_callout, sc);
	}
}

static usbd_status
netusbee_open(struct usbd_pipe *pipe)
{
	struct usbd_bus *bus = pipe->up_dev->ud_bus;

	if (pipe->up_dev->ud_addr != bus->ub_rhaddr) {
		switch (UE_GET_XFERTYPE(pipe->up_endpoint->ue_edesc->bmAttributes)) {
		case UE_CONTROL:
			pipe->up_methods = &netusbee_ctrl_methods;
			return USBD_NORMAL_COMPLETION;
		case UE_BULK:
		case UE_INTERRUPT:
			pipe->up_methods = &netusbee_data_methods;
			return USBD_NORMAL_COMPLETION;
		default:
			return USBD_INVAL;
		}
	}
	if (pipe->up_endpoint->ue_edesc->bEndpointAddress == USB_CONTROL_ENDPOINT)
		pipe->up_methods = &roothub_ctrl_methods;
	else if (pipe->up_endpoint->ue_edesc->bEndpointAddress ==
	    (UE_DIR_IN | USBROOTHUB_INTR_ENDPT))
		pipe->up_methods = &netusbee_intr_methods;
	else
		return USBD_INVAL;
	return USBD_NORMAL_COMPLETION;
}

static int
netusbee_rhctrl(struct usbd_bus *bus, usb_device_request_t *req, void *buf,
	int buflen)
{
	struct netusbee_softc *sc = bus->ub_hcpriv;
	bool ownlock = !bus->ub_usepolling;
	uint32_t ps;
	uint16_t len, value, index;
	int port, status, change;

	USBHIST_FUNC();
	USBHIST_CALLED(usbdebug);
	len = UGETW(req->wLength);
	value = UGETW(req->wValue);
	index = UGETW(req->wIndex);
	port = (int)index - 1;
	if (ownlock)
		mutex_enter(&sc->sc_lock);
#define RH_RETURN(v) do { \
	if (ownlock) \
		mutex_exit(&sc->sc_lock); \
	return (v); \
} while (0)
#define RH_PORT_REG(n) (ISP_HCRHPORT1 + (n))
#define RH_REQ(r, t) ((r) | ((t) << 8))
	switch (RH_REQ(req->bRequest, req->bmRequestType)) {
	case RH_REQ(UR_GET_DESCRIPTOR, UT_READ_CLASS_DEVICE): {
		usb_hub_descriptor_t hd;

		if (len < USB_HUB_DESCRIPTOR_SIZE)
			RH_RETURN(-1);
		memset(&hd, 0, sizeof(hd));
		hd.bDescLength = USB_HUB_DESCRIPTOR_SIZE;
		hd.bDescriptorType = UDESC_HUB;
		hd.bNbrPorts = 2;
		USETW(hd.wHubCharacteristics, UHD_PWR_NO_SWITCH | UHD_OC_NONE);
		hd.bPwrOn2PwrGood = 50;
		memcpy(buf, &hd, USB_HUB_DESCRIPTOR_SIZE);
		RH_RETURN(USB_HUB_DESCRIPTOR_SIZE);
	}
	case RH_REQ(UR_GET_STATUS, UT_READ_CLASS_DEVICE):
		if (len != 4)
			RH_RETURN(-1);
		memset(buf, 0, 4);
		RH_RETURN(4);
	case RH_REQ(UR_GET_STATUS, UT_READ_CLASS_OTHER):
		if (port < 0 || port > 1 || len != 4)
			RH_RETURN(-1);
		ps = netusbee_read_reg32(sc, RH_PORT_REG(port));
		status = 0;
		change = 0;
		if (ps & ISP_RH_PORT_CCS) status |= UPS_CURRENT_CONNECT_STATUS;
		if (ps & ISP_RH_PORT_PES) status |= UPS_PORT_ENABLED;
		if (ps & ISP_RH_PORT_PSS) status |= UPS_SUSPEND;
		if (ps & ISP_RH_PORT_POCI) status |= UPS_OVERCURRENT_INDICATOR;
		if (ps & ISP_RH_PORT_PRS) status |= UPS_RESET;
		if (ps & ISP_RH_PORT_PPS) status |= UPS_PORT_POWER;
		if (ps & ISP_RH_PORT_LSDA) status |= UPS_LOW_SPEED;
		if (ps & ISP_RH_PORT_CSC) change |= UPS_C_CONNECT_STATUS;
		if (ps & ISP_RH_PORT_PESC) change |= UPS_C_PORT_ENABLED;
		if (ps & ISP_RH_PORT_PSSC) change |= UPS_C_SUSPEND;
		if (ps & ISP_RH_PORT_OCIC) change |= UPS_C_OVERCURRENT_INDICATOR;
		if (ps & ISP_RH_PORT_PRSC) change |= UPS_C_PORT_RESET;
		USETW(((usb_port_status_t *)buf)->wPortStatus, status);
		USETW(((usb_port_status_t *)buf)->wPortChange, change);
		RH_RETURN(sizeof(usb_port_status_t));
	case RH_REQ(UR_SET_FEATURE, UT_WRITE_CLASS_OTHER):
		if (port < 0 || port > 1)
			RH_RETURN(-1);
		switch (value) {
		case UHF_PORT_POWER:
			netusbee_write_reg32(sc, RH_PORT_REG(port), ISP_RH_PORT_PPS);
			break;
		case UHF_PORT_RESET:
			netusbee_write_reg32(sc, RH_PORT_REG(port), ISP_RH_PORT_PRS);
			if (ownlock)
				mutex_exit(&sc->sc_lock);
			usb_delay_ms(bus, 50);
			if (ownlock)
				mutex_enter(&sc->sc_lock);
			break;
		case UHF_PORT_SUSPEND:
			netusbee_write_reg32(sc, RH_PORT_REG(port), ISP_RH_PORT_PSS);
			break;
		default:
			RH_RETURN(-1);
		}
		RH_RETURN(0);
	case RH_REQ(UR_CLEAR_FEATURE, UT_WRITE_CLASS_OTHER):
		if (port < 0 || port > 1)
			RH_RETURN(-1);
		switch (value) {
		/* Bit 9 is ClearPortPower on write (LSDA on read). */
		case UHF_PORT_POWER: ps = ISP_RH_PORT_LSDA; break;
		/* Bit 0 is ClearPortEnable on write (CCS on read). */
		case UHF_PORT_ENABLE: ps = ISP_RH_PORT_CCS; break;
		/* Bit 3 starts resume on write (POCI on read). */
		case UHF_PORT_SUSPEND: ps = ISP_RH_PORT_POCI; break;
		case UHF_C_PORT_CONNECTION: ps = ISP_RH_PORT_CSC; break;
		case UHF_C_PORT_ENABLE: ps = ISP_RH_PORT_PESC; break;
		case UHF_C_PORT_SUSPEND: ps = ISP_RH_PORT_PSSC; break;
		case UHF_C_PORT_OVER_CURRENT: ps = ISP_RH_PORT_OCIC; break;
		case UHF_C_PORT_RESET: ps = ISP_RH_PORT_PRSC; break;
		default: RH_RETURN(-1);
		}
		netusbee_write_reg32(sc, RH_PORT_REG(port), ps);
		RH_RETURN(0);
	default:
		/* usbroothub.c has already handled standard requests. */
		RH_RETURN(buflen);
	}
#undef RH_PORT_REG
#undef RH_REQ
#undef RH_RETURN
}

static void
netusbee_poll(struct usbd_bus *bus)
{
	struct netusbee_softc *sc = bus->ub_hcpriv;
	uint32_t p1, p2;

	USBHIST_FUNC();
	USBHIST_CALLED(usbdebug);
	if (sc->sc_busy)
		return;
	p1 = netusbee_read_reg32(sc, ISP_HCRHPORT1);
	p2 = netusbee_read_reg32(sc, ISP_HCRHPORT2);
	if (p1 != sc->sc_last_ports[0] || p2 != sc->sc_last_ports[1]) {
		/* Keep the change latched until a root-hub interrupt can report it. */
		if (sc->sc_intrxfer == NULL)
			return;
		if (!sc->sc_intr_pending) {
			sc->sc_intr_pending = true;
			usb_schedsoftintr(bus);
		}
	}
}

static void
netusbee_softintr(void *arg)
{
	struct usbd_bus *bus = arg;
	struct netusbee_softc *sc = bus->ub_hcpriv;
	struct usbd_xfer *xfer = sc->sc_intrxfer;
	uint32_t p1, p2;
	uint8_t *buf;

	if (sc->sc_busy) {
		/*
		 * The PTD engine owns the ROM-port register window until its
		 * synchronous transfer returns.  A soft interrupt that arrives
		 * while it is busy must be replayed when the engine is released.
		 */
		if (xfer != NULL && xfer->ux_status == USBD_IN_PROGRESS)
			sc->sc_intr_pending = true;
		return;
	}
	if (xfer == NULL || xfer->ux_status != USBD_IN_PROGRESS) {
		sc->sc_intr_pending = false;
		return;
	}
	sc->sc_intr_pending = false;
	p1 = netusbee_read_reg32(sc, ISP_HCRHPORT1);
	p2 = netusbee_read_reg32(sc, ISP_HCRHPORT2);
	/* Commit the sampled state only when this soft interrupt can handle it. */
	sc->sc_last_ports[0] = p1;
	sc->sc_last_ports[1] = p2;
	if ((p1 & ISP_RH_PORT_CHANGE) == 0 && (p2 & ISP_RH_PORT_CHANGE) == 0)
		return;
	if (xfer->ux_length < 1) {
		xfer->ux_status = USBD_INVAL;
		xfer->ux_actlen = 0;
	} else {
		buf = xfer->ux_buf;
		buf[0] = 0;
		if (p1 & ISP_RH_PORT_CHANGE) buf[0] |= 0x02;
		if (p2 & ISP_RH_PORT_CHANGE) buf[0] |= 0x04;
		xfer->ux_actlen = 1;
		xfer->ux_status = USBD_NORMAL_COMPLETION;
	}
	sc->sc_intrxfer = NULL;
	usb_transfer_complete(xfer);
}

static void
netusbee_poll_callout(void *arg)
{
	struct netusbee_softc *sc = arg;

	if (sc->sc_dying)
		return;
	mutex_enter(&sc->sc_lock);
	netusbee_poll(&sc->sc_bus);
	mutex_exit(&sc->sc_lock);
	callout_reset(&sc->sc_poll_callout, hz / 10, netusbee_poll_callout, sc);
}

static struct usbd_xfer *
netusbee_allocx(struct usbd_bus *bus, unsigned int nframes)
{
	return kmem_zalloc(sizeof(struct usbd_xfer), KM_SLEEP);
}

static void
netusbee_freex(struct usbd_bus *bus, struct usbd_xfer *xfer)
{
	kmem_free(xfer, sizeof(struct usbd_xfer));
}

static void
netusbee_abortx(struct usbd_xfer *xfer)
{
	struct netusbee_softc *sc = xfer->ux_bus->ub_hcpriv;

	/* usbdi.c completes the transfer after this bus method returns. */
	if (sc->sc_intrxfer == xfer)
		sc->sc_intrxfer = NULL;
}

static void
netusbee_abort(struct usbd_xfer *xfer)
{
	usbd_xfer_abort(xfer);
}

static bool
netusbee_dying(struct usbd_bus *bus)
{
	struct netusbee_softc *sc = bus->ub_hcpriv;
	return sc->sc_dying;
}

static void
netusbee_getlock(struct usbd_bus *bus, kmutex_t **lock)
{
	struct netusbee_softc *sc = bus->ub_hcpriv;
	*lock = &sc->sc_lock;
}

static usbd_status
netusbee_intr_transfer(struct usbd_xfer *xfer)
{
	return netusbee_intr_start(SIMPLEQ_FIRST(&xfer->ux_pipe->up_queue));
}

static usbd_status
netusbee_intr_start(struct usbd_xfer *xfer)
{
	struct netusbee_softc *sc = xfer->ux_bus->ub_hcpriv;

	if (sc->sc_dying)
		return USBD_IOERROR;
	KASSERT(sc->sc_intrxfer == NULL);

	/*
	 * Keep the root-hub interrupt transfer pending.  Port change bits are
	 * latched until uhub clears them in a later control request.  Completing
	 * inline here would make usb_transfer_complete() immediately restart this
	 * repeating transfer while the same change bit is still set, recursing
	 * without bound.  netusbee_poll() reports changes asynchronously.
	 */
	sc->sc_intrxfer = xfer;
	xfer->ux_status = USBD_IN_PROGRESS;
	return USBD_IN_PROGRESS;
}

static void
netusbee_intr_abort(struct usbd_xfer *xfer)
{
	usbd_xfer_abort(xfer);
}

static void
netusbee_intr_close(struct usbd_pipe *pipe)
{
	/* The xfer is removed by netusbee_intr_done(). */
}

static void
netusbee_intr_done(struct usbd_xfer *xfer)
{
	struct netusbee_softc *sc = xfer->ux_bus->ub_hcpriv;
	if (sc->sc_intrxfer == xfer) {
		sc->sc_intrxfer = NULL;
		sc->sc_intr_pending = false;
	}
}

static void
netusbee_noop(struct usbd_pipe *pipe)
{
}

static void
netusbee_clear_toggle(struct usbd_pipe *pipe)
{
	pipe->up_endpoint->ue_toggle = 0;
}

static void
netusbee_xfer_done(struct usbd_xfer *xfer)
{
}

static usbd_status
netusbee_data_transfer(struct usbd_xfer *xfer)
{
	return netusbee_transfer_start(SIMPLEQ_FIRST(&xfer->ux_pipe->up_queue));
}

static usbd_status
netusbee_ctrl_transfer(struct usbd_xfer *xfer)
{
	return netusbee_transfer_start(SIMPLEQ_FIRST(&xfer->ux_pipe->up_queue));
}

/*
 * The ISP1160 has no host DMA engine on the NetUSBee. Submit one Philips
 * transfer descriptor at a time through its ATL FIFO and poll completion.
 */
static usbd_status
netusbee_transfer_start(struct usbd_xfer *xfer)
{
	struct usbd_pipe *pipe = xfer->ux_pipe;
	struct usbd_device *dev = pipe->up_dev;
	struct netusbee_softc *sc = dev->ud_bus->ub_hcpriv;
	struct timeval retry_deadline, now;
	usb_endpoint_descriptor_t *ed = pipe->up_endpoint->ue_edesc;
	uint8_t addr = dev->ud_addr;
	uint8_t ep = UE_GET_ADDR(ed->bEndpointAddress);
	uint8_t dir = UE_GET_DIR(ed->bEndpointAddress) == UE_DIR_IN;
	uint8_t low = dev->ud_speed == USB_SPEED_LOW;
	uint8_t type = UE_GET_XFERTYPE(ed->bmAttributes);
	uint16_t mps = UGETW(ed->wMaxPacketSize) & 0x7ff;
	uint32_t done = 0;
	uint16_t actual, requested, chunk, raw;
	uint8_t toggle;
	usbd_status err = USBD_NORMAL_COMPLETION;
	uint8_t *data = xfer->ux_buf;
	int retries, retry_limit;
	bool send_zlp;
	bool ownbusy = false;

	USBHIST_FUNC();
	USBHIST_CALLED(usbdebug);
	/* usbdi.c queues a fresh xfer with USBD_NOT_STARTED. */
	xfer->ux_status = USBD_IN_PROGRESS;
	if (sc->sc_dying || mps == 0) {
		err = USBD_INVAL;
		goto complete;
	}
	if (sc->sc_busy) {
		err = USBD_IN_USE;
		goto complete;
	}
	sc->sc_busy = true;
	ownbusy = true;
	if (type == UE_CONTROL) {
		usb_device_request_t *req = &xfer->ux_request;
		uint8_t data_in = (req->bmRequestType & UT_READ) != 0;

		requested = MIN(xfer->ux_length, UGETW(req->wLength));
		err = netusbee_control_packet(sc, xfer, addr, ep, low, 0, 0, req,
		    sizeof(*req), &actual);
		if (err != USBD_NORMAL_COMPLETION)
			goto complete;
		toggle = 1;
		while (done < requested) {
			chunk = MIN(mps, requested - done);
			err = netusbee_control_packet(sc, xfer, addr, ep, low, data_in,
			    toggle, data + done, chunk, &actual);
			if (err != USBD_NORMAL_COMPLETION && err != USBD_SHORT_XFER)
				goto complete;
			done += actual;
			toggle ^= 1;
			if (actual < chunk)
				break;
		}
		/* USB control status stage always uses DATA1. */
		err = netusbee_control_packet(sc, xfer, addr, ep, low, !data_in, 1,
		    NULL, 0, &actual);
		goto complete;
	}

	retry_limit = type == UE_INTERRUPT ? 0 :
	    (xfer->ux_timeout > 0 ? xfer->ux_timeout : 5000);
	getmicrouptime(&retry_deadline);
	retry_deadline.tv_sec += retry_limit / 1000;
	retry_deadline.tv_usec += (retry_limit % 1000) * 1000;
	if (retry_deadline.tv_usec >= 1000000) {
		retry_deadline.tv_sec++;
		retry_deadline.tv_usec -= 1000000;
	}
	send_zlp = !dir && xfer->ux_length != 0 &&
	    (xfer->ux_flags & USBD_FORCE_SHORT_XFER) != 0 &&
	    (xfer->ux_length % mps) == 0;
	toggle = pipe->up_endpoint->ue_toggle;
	do {
		chunk = done < xfer->ux_length ? MIN(mps, xfer->ux_length - done) : 0;
		retries = 0;
		for (;;) {
			err = netusbee_packet(sc, xfer, addr, ep, low, dir, toggle,
			    chunk == 0 ? NULL : data + done, chunk, &actual, &raw);
			if (err != USBD_TIMEOUT)
				break;
			getmicrouptime(&now);
			if (retries++ >= retry_limit ||
			    now.tv_sec > retry_deadline.tv_sec ||
			    (now.tv_sec == retry_deadline.tv_sec &&
			    now.tv_usec >= retry_deadline.tv_usec)) {
				break;
			}
			usb_delay_ms_locked(&sc->sc_bus, 1, &sc->sc_lock);
			if (xfer->ux_status != USBD_IN_PROGRESS) {
				sc->sc_busy = false;
				ownbusy = false;
				netusbee_poll(&sc->sc_bus);
				if (sc->sc_intr_pending)
					netusbee_softintr(&sc->sc_bus);
				return USBD_IN_PROGRESS;
			}
		}
		if (err != USBD_NORMAL_COMPLETION && err != USBD_SHORT_XFER)
			break;
		done += actual;
		toggle ^= 1;
		if (chunk == 0) {
			send_zlp = false;
			break;
		}
		if (actual < chunk)
			break;
	} while (done < xfer->ux_length || send_zlp);
	pipe->up_endpoint->ue_toggle = toggle;

complete:
	if (ownbusy) {
		sc->sc_busy = false;
		/* Do not let a continuous device retry stream starve hotplug. */
		netusbee_poll(&sc->sc_bus);
		/*
		 * poll schedules asynchronously, but usb_transfer_complete() below
		 * can run a recovery callback that starts another synchronous PTD
		 * before that soft interrupt gets the bus lock.  Drain it now while
		 * the controller is idle, so a latched disconnect is not lost again.
		 */
		if (sc->sc_intr_pending)
			netusbee_softintr(&sc->sc_bus);
	}
	if (xfer->ux_status != USBD_IN_PROGRESS)
		return USBD_IN_PROGRESS;
	xfer->ux_actlen = done;
	xfer->ux_status = err;
	usb_transfer_complete(xfer);
	return USBD_IN_PROGRESS;
}

static usbd_status
netusbee_control_packet(struct netusbee_softc *sc, struct usbd_xfer *xfer,
	uint8_t addr, uint8_t ep, uint8_t low, uint8_t dir, uint8_t toggle,
	void *data, uint16_t len, uint16_t *actualp)
{
	struct timeval deadline, now;
	uint16_t raw;
	usbd_status err;
	int retries, limit = xfer->ux_timeout > 0 ? xfer->ux_timeout : 5000;
	usb_device_request_t *req = &xfer->ux_request;

	/*
	 * Bound retries by elapsed time, not just attempt count. Each ROM-port
	 * PTD round trip can take far longer than the one-millisecond retry delay.
	 */
	getmicrouptime(&deadline);
	deadline.tv_sec += limit / 1000;
	deadline.tv_usec += (limit % 1000) * 1000;
	if (deadline.tv_usec >= 1000000) {
		deadline.tv_sec++;
		deadline.tv_usec -= 1000000;
	}

	for (retries = 0; ; retries++) {
		err = netusbee_packet(sc, xfer, addr, ep, low, dir, toggle,
		    data, len, actualp, &raw);
		if (err != USBD_TIMEOUT)
			return err;
		getmicrouptime(&now);
		if (now.tv_sec > deadline.tv_sec ||
		    (now.tv_sec == deadline.tv_sec &&
		    now.tv_usec >= deadline.tv_usec) || retries >= limit) {
			return err;
		}
		usb_delay_ms_locked(&sc->sc_bus, 1, &sc->sc_lock);
		if (xfer->ux_status != USBD_IN_PROGRESS)
			return xfer->ux_status;
	}
}

static usbd_status
netusbee_packet(struct netusbee_softc *sc, struct usbd_xfer *xfer,
	uint8_t addr, uint8_t ep, uint8_t low, uint8_t dir, uint8_t toggle,
	void *data, uint16_t len, uint16_t *actualp, uint16_t *rawp)
{
	uint16_t count, mps, flags, faddr, cc, actual;
	uint16_t fifo_len;
	int i, s, timeout;
	uint32_t stat;
	usbd_status err;
	uint8_t type = UE_GET_XFERTYPE(
	    xfer->ux_pipe->up_endpoint->ue_edesc->bmAttributes);
	bool setup = (data == &xfer->ux_request);

	USBHIST_FUNC();
	*rawp = 0xffff;
	USBHIST_CALLED(usbdebug);
	if (len > 1023 || (netusbee_read_reg(sc, ISP_HCBUFSTAT) &
		ISP_HCBUF_ATL_FULL) != 0)
		return USBD_IN_USE;

	count = ISP_PTD_CC_MASK | ISP_PTD_ACTIVE |
	    (toggle ? ISP_PTD_TOGGLE : 0);
	mps = (UGETW(xfer->ux_pipe->up_endpoint->ue_edesc->wMaxPacketSize) &
	    ISP_PTD_MPS_MASK) | ISP_PTD_LAST | (ep << ISP_PTD_EP_SHIFT) |
	    (low ? ISP_PTD_SPEED_LOW : 0);
	flags = len | (setup ? 0 : (dir ? ISP_PTD_DIR_IN : ISP_PTD_DIR_OUT)) |
	    (type == UE_INTERRUPT ? ISP_PTD_INTERRUPT : 0);
	faddr = addr;
	fifo_len = sizeof(uint16_t) * 4 +
	    ((setup || !dir) ? roundup2(len, 4) : 0);

	/* Clear stale FIFO completion, select ATL write mode, and queue the PTD. */
	/*
	 * EtherNEC polls the same ROM port at splnet.  Keep the command,
	 * descriptor, and optional OUT payload together so its NE2000 accesses
	 * cannot corrupt an in-progress ISP1160 FIFO transaction.
	 */
	s = splnet();
	netusbee_write_reg(sc, ISP_HCUPINT, ISP_HCUPINT_AIIEOT);
	netusbee_write_reg(sc, ISP_HCXFERCTR, fifo_len);
	NETUSBEE_HIST(2, "PTD submit addr=%u ep=%u flags=%04x len=%u",
	    (unsigned int)addr, (unsigned int)ep, (unsigned int)flags,
	    (unsigned int)len);
	netusbee_command(sc, ISP_HCATLPORT | ISP_WRITE);
	netusbee_write_data(sc, count);
	netusbee_write_data(sc, mps);
	netusbee_write_data(sc, flags);
	netusbee_write_data(sc, faddr);
	if ((setup || !dir) && len != 0 && netusbee_fifo_write(sc, data, len) != 0) {
		splx(s);
		return USBD_IOERROR;
	}
	NETUSBEE_HIST(2, "PTD FIFO queued addr=%u ep=%u", (unsigned int)addr,
	    (unsigned int)ep, 0, 0);
	splx(s);

	timeout = 1000;
	for (i = 0; i < timeout; i++) {
		stat = netusbee_read_reg(sc, ISP_HCBUFSTAT);
		if (stat & ISP_HCBUF_ATL_DONE)
			break;
		delay(1);
	}
	if (i == timeout) {
		aprint_error_dev(sc->sc_dev,
		    "ATL FIFO timed out; resetting ISP1160\n");
		if (netusbee_init_hw(sc) != 0) {
			sc->sc_dying = true;
			return USBD_IOERROR;
		}
		return USBD_TIMEOUT;
	}
	NETUSBEE_HIST(2, "ATL done polls=%u", (unsigned int)i, 0, 0, 0);

	/* Read the returned PTD, followed by any IN data. */
	/* Do not allow EtherNEC's poller to interleave with FIFO readback. */
	s = splnet();
	netusbee_write_reg(sc, ISP_HCUPINT, ISP_HCUPINT_AIIEOT);
	netusbee_write_reg(sc, ISP_HCXFERCTR,
	    sizeof(uint16_t) * 4 + (dir ? roundup2(len, 4) : 0));
	netusbee_command(sc, ISP_HCATLPORT);
	count = netusbee_read_data(sc);
	*rawp = count;
	mps = netusbee_read_data(sc);
	flags = netusbee_read_data(sc);
	faddr = netusbee_read_data(sc);
	actual = count & ISP_PTD_COUNT_MASK;
	cc = (count & ISP_PTD_CC_MASK) >> 12;
	NETUSBEE_HIST(2, "PTD done addr=%u ep=%u raw=%04x flags=%04x",
	    (unsigned int)addr, (unsigned int)ep, (unsigned int)count,
	    (unsigned int)flags);
	NETUSBEE_HIST(2, "PTD result actual=%u cc=%u",
	    (unsigned int)actual, (unsigned int)cc, 0, 0);
	/* Drain the complete reserved IN area, even on an invalid PTD. */
	if (dir && len != 0 && netusbee_fifo_read(sc, data, len,
	    (cc == ISP_PTD_CC_NOERROR || cc == ISP_PTD_CC_UNDERRUN) &&
	    actual <= len ? actual : 0) != 0) {
		splx(s);
		return USBD_IOERROR;
	}
	splx(s);
	if (actual > len)
		return USBD_IOERROR;
	*actualp = actual;
	/* A PTD still marked active was not completed by the controller. */
	if ((count & ISP_PTD_ACTIVE) != 0)
		return USBD_TIMEOUT;
	/* FreeMiNT documents an ISP1160 B5_5 NAK as CC=0/count=0. */
	if (type == UE_INTERRUPT && dir && len != 0 &&
	    cc == ISP_PTD_CC_NOERROR && actual == 0)
		return USBD_TIMEOUT;
	switch (cc) {
	case ISP_PTD_CC_NOERROR:
		err = USBD_NORMAL_COMPLETION;
		break;
	case ISP_PTD_CC_STALL:
		err = USBD_STALLED;
		break;
	case ISP_PTD_CC_NORESPONSE:
	case ISP_PTD_CC_NOTACCESSED:
		err = USBD_TIMEOUT;
		break;
	case ISP_PTD_CC_UNDERRUN:
		err = dir ? USBD_NORMAL_COMPLETION : USBD_IOERROR;
		break;
	default:
		err = USBD_IOERROR;
		break;
	}
	return err;
}

static int
netusbee_fifo_write(struct netusbee_softc *sc, const void *buf, size_t len)
{
	const uint8_t *p = buf;
	size_t i;
	uint16_t word;

	for (i = 0; i < len; i += 2) {
		word = p[i];
		if (i + 1 < len)
			word |= (uint16_t)p[i + 1] << 8;
		netusbee_write_data(sc, word);
	}
	if ((len & 3) == 1 || (len & 3) == 2)
		netusbee_write_data(sc, 0);
	return 0;
}

static int
netusbee_fifo_read(struct netusbee_softc *sc, void *buf, size_t len,
    size_t copylen)
{
	uint8_t *p = buf;
	size_t i;
	uint16_t word;

	for (i = 0; i < len; i += 2) {
		word = netusbee_read_data(sc);
		if (i < copylen)
			p[i] = word & 0xff;
		if (i + 1 < copylen)
			p[i + 1] = word >> 8;
	}
	if ((len & 3) == 1 || (len & 3) == 2)
		(void)netusbee_read_data(sc);
	return 0;
}
