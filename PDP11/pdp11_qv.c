/*
   qv           Terak video board
*/

#include "pdp11_defs.h"
#include "sim_video.h"

#define QV_XSIZE        640
#define QV_YSIZE        240
#define QV_MEMSIZE      4096

#define QVVIR_WR	0017417		/* 0-3 scanline number, 8-12 page row */
#define QVVCR_WR	0004677
/*
 * 0-2	character display zone blanking (lower, middle, upper)
 * 3-5	graphic -//-
 * 7	buffer select (0 - page buffer, 1 - generator buffer)
 * 8	audio d/a control bit
 * 11	continuous 780hz tone
 */
#define QVVC_V_BUF      7                               /* 0200 done */
#define QVVC_BUF        (1u << QVVC_V_BUF)

#define EMRCSR_RD	(CSR_DONE | CSR_IE)
#define EMRCSR_WR	CSR_IE

#define EMTCSR_LTC	0004000
#define EMTCSR_RD	(CSR_DONE | CSR_IE | EMTCSR_LTC)
#define EMTCSR_WR	CSR_IE

extern int32 tmxr_poll;                                 /* calibrated delay */

VID_DISPLAY *qv_vptr = NULL;

uint32 qv_vcr = 0;                                      /* Control/status */
uint32 qv_vir = 0;                                      /* Control/status */
uint32 qv_gar = 0;                                      /* Control/status */
uint32 qv_edb = 0;                                      /* Control/status */
uint32 qv_esr = 0;                                      /* Control/status */
uint32 qv_kdr = 0;                                      /* Control/status */
uint32 qv_ksr = 0;                                      /* Control/status */
uint8 *qv_textbuf = NULL;                               /* Text memory */
uint8 *qv_chargen = NULL;                               /* Character generator */
uint32 *qv_lines = NULL;                                /* Video Display Lines */
uint32 qv_palette[2];                                   /* Monochrome palette */
t_bool qv_active = FALSE;

/* debugging bitmaps */
#define DBG_TRC  0x0001                                 /* trace routine calls */
#define DBG_INI  0x0002                                 /* display setup/init sequence info */
#define DBG_REG  0x0004                                 /* trace read/write registers */
#define DBG_REQ  0x0008                                 /* display transfer requests */
#define DBG_DSK  0x0010                                 /* display sim_disk activities */
#define DBG_DAT  0x0020                                 /* display transfer data */

DEBTAB qv_debug[] = {
    {"TRACE",  DBG_TRC, "trace routine calls"},
    {"INIT",   DBG_INI, "display setup/init sequence info"},
    {"REG",    DBG_REG, "trace read/write registers"},
    {"REQ",    DBG_REQ, "display transfer requests"},
    {"DISK",   DBG_DSK, "display sim_disk activities"},
    {"DATA",   DBG_DAT, "display transfer data"},
    {0}
};

t_stat qv_rd (int32 *data, int32 PA, int32 access);
t_stat qv_wr (int32 data, int32 PA, int32 access);
t_stat qv_svc (UNIT *uptr);
t_stat qv_reset (DEVICE *dptr);

t_stat qvm_rd (int32 *data, int32 PA, int32 access);
t_stat qvm_wr (int32 data, int32 PA, int32 access);
t_stat qvm_reset (DEVICE *dptr);

t_stat qvti_rd (int32 *data, int32 PA, int32 access);
t_stat qvti_wr (int32 data, int32 PA, int32 access);
t_stat qvti_svc (UNIT *uptr);
t_stat qvti_reset (DEVICE *dptr);
static uint8 qvti_translate_key(SIM_KEY_EVENT *kev);

t_stat qvto_rd (int32 *data, int32 PA, int32 access);
t_stat qvto_wr (int32 data, int32 PA, int32 access);
t_stat qvto_svc (UNIT *uptr);
t_stat qvto_reset (DEVICE *dptr);

#define IOLN_QV         010
#define IOLN_QV_MEM     010000
#define IOLN_QV_TTY     04

DIB qv_dib = {
    IOBA_AUTO, IOLN_QV, &qv_rd, &qv_wr,
    1, IVCL (QVEM), VEC_AUTO, { NULL }, IOLN_QV,
    };

DIB qvm_dib = {
    IOPAGEBASE, IOLN_QV_MEM, &qvm_rd, &qvm_wr, 0
    };

DIB qvti_dib = {
    IOBA_AUTO, IOLN_QV_TTY, &qvti_rd, &qvti_wr,
    1, IVCL (QVTI), VEC_AUTO, { NULL }, IOLN_QV_TTY,
    };

DIB qvto_dib = {
    IOBA_AUTO, IOLN_QV_TTY, &qvto_rd, &qvto_wr,
    1, IVCL (QVTO), VEC_AUTO, { NULL }, IOLN_QV_TTY,
    };

UNIT qv_unit = {
    UDATA (&qv_svc, 0, 0) };

UNIT qvm_unit = {
    UDATA (&qv_svc, 0, 0) };

UNIT qvti_unit = {
    UDATA (&qvti_svc, 0, 0) };

UNIT qvto_unit = {
    UDATA (&qvto_svc, 0, 0), 480 };

REG qv_reg[] = {
    { ORDATA (VIR, qv_vir, 16) },
    { ORDATA (VCR, qv_vcr, 16) },
    { ORDATA (GAR, qv_gar, 16) },
    { NULL }
    };

REG qvti_reg[] = {
    { ORDATA (KDR, qv_kdr, 16) },
    { ORDATA (KSR, qv_ksr, 16) },
    { NULL }
    };

REG qvto_reg[] = {
    { ORDATA (EDB, qv_edb, 16) },
    { ORDATA (ESR, qv_esr, 16) },
    { NULL }
    };

MTAB qv_mod[] = {
    { MTAB_XTD|MTAB_VDV|MTAB_VALR, 004, "ADDRESS", "ADDRESS",
      &set_addr, &show_addr, NULL },
    { MTAB_XTD|MTAB_VDV|MTAB_VALR, 0, "VECTOR", "VECTOR",
      &set_vec, &show_vec, NULL },
    { 0 }
    };

MTAB qvm_mod[] = {
    { MTAB_XTD|MTAB_VDV|MTAB_VALR, 004, "ADDRESS", "ADDRESS",
      &set_addr, &show_addr, NULL },
    { 0 }
    };

DEVICE qv_dev = {
    "QV", &qv_unit, qv_reg, qv_mod,
    1, 8, 20, 1, 8, 8, // numunits, aradix, awidth, aincr, dradix, dwidth
    NULL, NULL, &qv_reset,
    NULL, NULL, NULL,
    &qv_dib, DEV_DIS | DEV_DISABLE | DEV_QBUS | DEV_DEBUG,
    0, qv_debug
    };

DEVICE qvm_dev = {
    "QVM", &qvm_unit, NULL, qvm_mod,
    1, 8, 20, 1, 8, 8,
    NULL, NULL, &qvm_reset,
    NULL, NULL, NULL,
    &qvm_dib, DEV_DIS | DEV_DISABLE | DEV_QBUS | DEV_DEBUG,
    0, qv_debug
    };

DEVICE qvti_dev = {
    "QVTI", &qvti_unit, qvti_reg, qv_mod,
    1, 8, 20, 1, 8, 8, // numunits, aradix, awidth, aincr, dradix, dwidth
    NULL, NULL, &qvti_reset,
    NULL, NULL, NULL,
    &qvti_dib, DEV_DIS | DEV_DISABLE | DEV_QBUS | DEV_DEBUG,
    0, qv_debug
    };

DEVICE qvto_dev = {
    "QVTO", &qvto_unit, qvto_reg, qv_mod,
    1, 8, 20, 1, 8, 8, // numunits, aradix, awidth, aincr, dradix, dwidth
    NULL, NULL, &qvto_reset,
    NULL, NULL, NULL,
    &qvto_dib, DEV_DIS | DEV_DISABLE | DEV_QBUS | DEV_DEBUG,
    0, qv_debug
    };

t_stat qv_rd (int32 *data, int32 PA, int32 access)
{
switch ((PA >> 1) & 3) {                                /* decode PA<1> */
    case 0:
	*data = qv_gar;
	break;

    case 1:
	*data = qv_vir;
	break;

    case 2:
	*data = qv_vcr;
	break;

    case 3:
	*data = qv_edb;
	break;
    }

sim_debug (DBG_REG, &qv_dev, "%06o == %06o\n", PA, *data);

return SCPE_OK;
}

t_stat qv_wr (int32 data, int32 PA, int32 access)
{
sim_debug (DBG_REG, &qv_dev, "%06o <- %06o (%s)\n", PA, data, access == WRITEB ? "byte" : "word");

if (access == WRITEB) return SCPE_OK;

switch ((PA >> 1) & 3) {                                /* decode PA<1> */
    case 0:
	qv_gar = data & ~1;				/* FIXME must be between 020000 and 0160000 */
	break;

    case 1:
        qv_vir = (qv_vir & ~QVVIR_WR) | (data & QVVIR_WR);
	break;

    case 2:
        qv_vcr = (qv_vcr & ~QVVCR_WR) | (data & QVVCR_WR);
	break;

    case 3:
	qv_edb = data;
	break;
    }

return SCPE_OK;
}

t_stat qv_svc (UNIT *uptr)
{
for (int y = 0; y < QV_YSIZE; y++) {
    const int g = qv_vcr & (1 << (5 - (y / 80))) ? 1 : 0;
    const int t = qv_vcr & (1 << (2 - (y / 80))) ? 1 : 0;

    for (int x = 0; x < 20; x++) {
	uint16 gfx = g ? RdMemW(qv_gar + (y * 40) + x + x) : 0; // FIXME wrap around
	uint32 gft = 0;

	if (t) {
	    const uint16 s = y + (qv_vir & 15);
	    const uint16 a = ((((s / 10) + (qv_vir >> 8)) % 25) << 7) + (x << 2);

	    uint8 code = qv_textbuf[a];
	    gft  = qv_chargen[(code << 4) + (s % 10)];

	    code = qv_textbuf[a + 1];
	    gft |= qv_chargen[(code << 4) + (s % 10)] << 8;

	    code = qv_textbuf[a + 2];
	    gft |= qv_chargen[(code << 4) + (s % 10)] << 16;

	    code = qv_textbuf[a + 3];
	    gft |= qv_chargen[(code << 4) + (s % 10)] << 24;
	    }

	for (int b = 0; b < 32; b++) {
	    qv_lines[QV_XSIZE * (y * 2)     + x * 32 + b] =
	    qv_lines[QV_XSIZE * (y * 2 + 1) + x * 32 + b] =
	    qv_palette[((gfx >> (b >> 1)) & 1) | ((gft >> b) & 1)];
	    }
	}
    }

vid_draw_window (qv_vptr, 0, 0, QV_XSIZE, QV_YSIZE * 2, qv_lines);
vid_refresh_window (qv_vptr);
sim_clock_coschedule (uptr, tmxr_poll);                 /* reactivate */
return SCPE_OK;
}

t_stat qv_reset (DEVICE *dptr)
{
uint32 i;
t_stat r;

sim_cancel (&qv_unit);                                  /* stop poll */

if (dptr->flags & DEV_DIS) {
    if (qv_active) {
        free (qv_textbuf);
        qv_textbuf = NULL;
        free (qv_chargen);
        qv_chargen = NULL;
        free (qv_lines);
        qv_lines = NULL;
        qv_active = FALSE;
        return vid_close ();
        }
    else
        return SCPE_OK;
    }

if (!qv_active)  {
    r = vid_open_window (&qv_vptr, &qv_dev, "Display", QV_XSIZE, QV_YSIZE * 2, SIM_VID_RESIZABLE);
    if (r != SCPE_OK)
        return r;
    qv_textbuf = (uint8 *) calloc (QV_MEMSIZE, sizeof (uint8));
    if (qv_textbuf == NULL) {
        vid_close ();
        return SCPE_MEM;
        }
    qv_chargen = (uint8 *) calloc (QV_MEMSIZE, sizeof (uint8));
    if (qv_chargen == NULL) {
        free (qv_textbuf);
        qv_textbuf = NULL;
        vid_close ();
        return SCPE_MEM;
        }
    qv_lines = (uint32 *) calloc (QV_XSIZE*QV_YSIZE*2, sizeof (uint32));
    if (qv_lines == NULL) {
        free (qv_textbuf);
        qv_textbuf = NULL;
        free (qv_chargen);
        qv_chargen = NULL;
        vid_close ();
        return SCPE_MEM;
        }
    qv_palette[0] = vid_map_rgb_window (qv_vptr, 0x00, 0x00, 0x00);     /* black */
    qv_palette[1] = vid_map_rgb_window (qv_vptr, 0xFF, 0xFF, 0xFF);     /* white */
    qv_active = TRUE;
    sim_printf ("Terak Display Created.\n");
    }
sim_activate_abs (&qv_unit, tmxr_poll);
return auto_config (dptr->name, (dptr->flags & DEV_DIS) ? 0 : 1);
}

/**/

t_stat qvm_rd (int32 *data, int32 PA, int32 access)
{
const uint8 *p = (qv_vcr & QVVC_BUF) ? qv_chargen : qv_textbuf;
PA = PA & (QV_MEMSIZE - 1) & ~1;
*data = p[PA] | (p[PA + 1] << 8);
sim_debug (DBG_DAT, &qvm_dev, "%06o (%d) == %06o\n", PA, qv_vcr & QVVC_BUF, *data);

return SCPE_OK;
}

t_stat qvm_wr (int32 data, int32 PA, int32 access)
{
uint8 *p = (qv_vcr & QVVC_BUF) ? qv_chargen : qv_textbuf;
PA = PA & (QV_MEMSIZE - 1);
if (access == WRITEB)
    p[PA] = data;
else if (access == WRITE || access == WRITEC) {
    p[PA] = data;
    p[PA | 1] = data >> 8;
    }

sim_debug (DBG_DAT, &qvm_dev, "%06o (%d) <- %06o (%s)\n", PA, qv_vcr & QVVC_BUF, data, access == WRITEB ? "byte" : "word");

return SCPE_OK;
}


t_stat qvm_reset (DEVICE *dptr)
{
sim_cancel (&qvm_unit);                                  /* stop poll */
return auto_config (dptr->name, (dptr->flags & DEV_DIS) ? 0 : 1);
}

//

t_stat qvti_rd (int32 *data, int32 PA, int32 access)
{
switch ((PA >> 1) & 01) {                               /* decode PA<1> */

    case 00:                                            /* tto csr */
        *data = (qv_ksr & EMRCSR_RD);
        break;

    case 01:                                            /* tto buf */
        *data = qv_kdr;
	if (access != READC) {
	    qv_ksr &= ~CSR_DONE;
	    if (qv_ksr & CSR_IE)
		CLR_INT (QVTI);
	    }
        break;
        }                                               /* end switch PA */

sim_debug (DBG_REG, &qvti_dev, "%06o == %06o\n", PA, *data);

return SCPE_OK;
}

t_stat qvti_wr (int32 data, int32 PA, int32 access)
{
sim_debug (DBG_REG, &qvti_dev, "%06o <- %06o (%s)\n", PA, data, access == WRITEB ? "byte" : "word");

switch ((PA >> 1) & 01) {                               /* decode PA<1> */

    case 00:                                            /* tto csr */
        if (PA & 1)
            return SCPE_OK;
        if ((data & CSR_IE) == 0)
            CLR_INT (QVTO);
        else if ((qv_ksr & (CSR_DONE + CSR_IE)) == CSR_DONE)
            SET_INT (QVTO);
        qv_ksr = (qv_ksr & ~EMRCSR_WR) | (data & EMRCSR_WR);
        break;
        }                                               /* end switch PA */

return SCPE_OK;
}

#define KEY(NORMAL, SHIFTED) (shifted ? (SHIFTED) : (NORMAL))
#define CAPS(NORMAL, SHIFTED) (shifted || caps ? (SHIFTED) : (NORMAL))
#define CTL(NORMAL, SHIFTED, CTLED) \
  (control ? (CTLED) : CAPS(NORMAL, SHIFTED))

/*
 * Translate KEYBOARD event keys to Sol-20 ASCII
 */
static uint8 qvti_translate_key(SIM_KEY_EVENT *kev)
{
    static t_bool shifted = FALSE;
    static t_bool caps = FALSE;
    static t_bool control = FALSE;

    if (kev->state == SIM_KEYPRESS_UP) {
        switch (kev->key) {
            case SIM_KEY_SHIFT_L:
            case SIM_KEY_SHIFT_R:
              shifted = FALSE;
              break;

            case SIM_KEY_CTRL_L:
            case SIM_KEY_CTRL_R:
              control = FALSE;
              break;
        }
    }
    else { /* SIM_KEYPRESS_DOWN */
        switch (kev->key) {
            case SIM_KEY_SHIFT_L:
            case SIM_KEY_SHIFT_R:
                shifted = TRUE;
                break;

            case SIM_KEY_CAPS_LOCK:
                caps = !caps;
                break;

            case SIM_KEY_CTRL_L:
            case SIM_KEY_CTRL_R:
                control = TRUE;
                break;

            case SIM_KEY_0:
                return KEY ('0', ')');

            case SIM_KEY_1:
                return KEY ('1', '!');

            case SIM_KEY_2:
                return KEY ('2', '@');

            case SIM_KEY_3:
                return KEY ('3', '#');

            case SIM_KEY_4:
                return KEY ('4', '$');

            case SIM_KEY_5:
                return KEY ('5', '%');

            case SIM_KEY_6:
                return KEY ('6', '^');

            case SIM_KEY_7:
                return KEY ('7', '&');

            case SIM_KEY_8:
                return KEY ('8', '*');

            case SIM_KEY_9:
                return KEY ('9', '(');

            case SIM_KEY_A:
                return CTL ('a', 'A', 0x01);

            case SIM_KEY_B:
                return CTL ('b', 'B', 0x02);

            case SIM_KEY_C:
                return CTL ('c', 'C', 0x03);

            case SIM_KEY_D:
                return CTL ('d', 'D', 0x04);

            case SIM_KEY_E:
                return CTL ('e', 'E', 0x05);

            case SIM_KEY_F:
                return CTL ('f', 'F', 0x06);

            case SIM_KEY_G:
                return CTL ('g', 'G', 0x07);

            case SIM_KEY_H:
                return CTL ('h', 'H', 0x08);

            case SIM_KEY_I:
                return CTL ('i', 'I', 0x09);

            case SIM_KEY_J:
                return CTL ('j', 'J', 0x0a);

            case SIM_KEY_K:
                return CTL ('k', 'K', 0x0b);

            case SIM_KEY_L:
                return CTL ('l', 'L', 0x0c);

            case SIM_KEY_M:
                return CTL ('m', 'M', 0x0d);

            case SIM_KEY_N:
                return CTL ('n', 'N', 0x0e);

            case SIM_KEY_O:
                return CTL ('o', 'O', 0x0f);

            case SIM_KEY_P:
                return CTL ('p', 'P', 0x10);

            case SIM_KEY_Q:
                return CTL ('q', 'Q', 0x11);

            case SIM_KEY_R:
                return CTL ('r', 'R', 0x12);

            case SIM_KEY_S:
                return CTL ('s', 'S', 0x13);

            case SIM_KEY_T:
                return CTL ('t', 'T', 0x14);

            case SIM_KEY_U:
                return CTL ('u', 'U', 0x15);

            case SIM_KEY_V:
                return CTL ('v', 'V', 0x16);

            case SIM_KEY_W:
                return CTL ('w', 'W', 0x17);

            case SIM_KEY_X:
                return CTL ('x', 'X', 0x18);

            case SIM_KEY_Y:
                return CTL ('y', 'Y', 023); // 023 vs 031

            case SIM_KEY_Z:
                return CTL ('z', 'Z', 0x1a);

            case SIM_KEY_KP_END:
                return CTL (021, '1', 041);

            case SIM_KEY_KP_DOWN:
                return CTL (022, '2', 041);

            case SIM_KEY_KP_PAGE_DOWN:
                return KEY (037, '3');

            case SIM_KEY_KP_LEFT:
                return CTL ('~', '4', 041);

            case SIM_KEY_KP_5:
                return CTL ('`', '5', 041);

            case SIM_KEY_KP_RIGHT:
                return CTL (041, '6', 031);

            case SIM_KEY_KP_HOME:
                return CTL ('{', '7', 041);

            case SIM_KEY_KP_UP:
                return CTL ('}', '8', 041);

            case SIM_KEY_KP_PAGE_UP:
                return CTL (041, '9', 0200); // XXX

            case SIM_KEY_KP_INSERT:
                return CTL (003, '0', 041);

            case SIM_KEY_KP_DELETE:
                return KEY (0177, '.');

            case SIM_KEY_MINUS:
                return KEY ('-', '_');

            case SIM_KEY_EQUALS:
                return KEY ('=', '+');

            case SIM_KEY_LEFT_BRACKET:
                return CTL ('[', '{', 0x1e);

            case SIM_KEY_RIGHT_BRACKET:
                return CTL (']', '}', 0x1d);

            case SIM_KEY_SEMICOLON:
                return KEY (';', ':');

            case SIM_KEY_SINGLE_QUOTE:
                return KEY ('\'', '"');

            case SIM_KEY_BACKSLASH:
            case SIM_KEY_LEFT_BACKSLASH:
                return KEY ('\\', '|');

            case SIM_KEY_COMMA:
                return KEY (',', '<');

            case SIM_KEY_PERIOD:
                return KEY ('.', '>');

            case SIM_KEY_SLASH:
                return KEY ('/', '?');

            case SIM_KEY_ESC:
                return 0x1b;

            case SIM_KEY_BACKSPACE:
                return 0x08;

            case SIM_KEY_BACKQUOTE:
                return 0x0a;

            case SIM_KEY_TAB:
                return 0x09;

            case SIM_KEY_ENTER:
            case SIM_KEY_KP_ENTER:
                return 0x0d;

            case SIM_KEY_SPACE:
                return ' ';

            case SIM_KEY_UP:
                return 032;

            case SIM_KEY_DOWN:
                return 014;

            case SIM_KEY_LEFT:
                return 027;

            case SIM_KEY_RIGHT:
                return 013;

            default:
                sim_messagef(SCPE_OK, "Unmapped key = %02X\n", kev->key);
                break;
        }
    }

    return 0;
}


/* Terminal output service */

t_stat qvti_svc (UNIT *uptr)
{
SIM_KEY_EVENT kev;
uint8 c;

if (vid_poll_kb (&kev) == SCPE_OK) {                    /* poll keyboard */
    if ((c = qvti_translate_key(&kev))) {
	qv_kdr = c & 0177;
	qv_ksr |= CSR_DONE;
	if (qv_ksr & CSR_IE)
	    SET_INT (QVTI);
	}
    }

sim_activate_abs (&qvti_unit, tmxr_poll);

return SCPE_OK;
}

/* Terminal output reset */

t_stat qvti_reset (DEVICE *dptr)
{
qv_esr &= ~(CSR_IE | CSR_DONE);
CLR_INT (QVTI);
sim_cancel (&qvti_unit);                                 /* deactivate unit */
sim_activate_abs (&qvti_unit, tmxr_poll);
return auto_config (dptr->name, (dptr->flags & DEV_DIS) ? 0 : 1);
}

//

t_stat qvto_rd (int32 *data, int32 PA, int32 access)
{
switch ((PA >> 1) & 01) {                               /* decode PA<1> */

    case 00:                                            /* tto csr */
        *data = (qv_esr & EMTCSR_RD) | EMTCSR_LTC;
        break;

    case 01:                                            /* tto buf */
        *data = qv_edb;
	if (access != READC) {
	    qv_esr |= CSR_DONE;
	    sim_activate_after_abs (&qvto_unit, qvto_unit.wait); // FIXME
	    }
        break;
        }                                               /* end switch PA */

sim_debug (DBG_REG, &qvto_dev, "%06o == %06o\n", PA, *data);

return SCPE_OK;
}

t_stat qvto_wr (int32 data, int32 PA, int32 access)
{
sim_debug (DBG_REG, &qvto_dev, "%06o <- %06o '%c' (%s)\n", PA, data, isprint(data) ? data : ' ',
    access == WRITEB ? "byte" : "word");

switch ((PA >> 1) & 01) {                               /* decode PA<1> */

    case 00:                                            /* tto csr */
        if (PA & 1)
            return SCPE_OK;
        if ((data & CSR_IE) == 0)
            CLR_INT (QVTO);
        else if ((qv_esr & (CSR_DONE + CSR_IE)) == CSR_DONE)
            SET_INT (QVTO);
        qv_esr = (qv_esr & ~EMTCSR_WR) | (data & EMTCSR_WR);
        return SCPE_OK;

    case 01:                                            /* tto buf */
        if ((PA & 1) == 0)
            qv_edb = data & 0377;
        qv_esr = qv_esr & ~CSR_DONE;
        if (qv_esr & CSR_IE)
	    CLR_INT (QVTO);
	SET_INT (QVEM);
        return SCPE_OK;
        }                                               /* end switch PA */

return SCPE_NXM;
}

/* Terminal output service */

t_stat qvto_svc (UNIT *uptr)
{
if (qv_esr & CSR_IE)
    SET_INT (QVTO);
return SCPE_OK;
}

/* Terminal output reset */

t_stat qvto_reset (DEVICE *dptr)
{
qv_esr &= ~CSR_IE;
qv_esr = CSR_DONE;
CLR_INT (QVTO);
CLR_INT (QVEM);
sim_cancel (&qvto_unit);                                 /* deactivate unit */
return auto_config (dptr->name, (dptr->flags & DEV_DIS) ? 0 : 1);
}
