/*
   qx           Terak QX floppy disk

   An RX01 diskette consists of 77 tracks, each with 26 sectors of 128B.
   Tracks are numbered 0-76, sectors 1-26.
*/

#include "pdp11_defs.h"

#define QX_NUMTR        77                              /* tracks/disk */
#define QX_M_TRACK      0377
#define QX_NUMSC        26                              /* sectors/track */
#define QX_M_SECTOR     0177
#define QX_NUMBY        128                             /* bytes/sector */
#define QX_SIZE         (QX_NUMTR * QX_NUMSC * QX_NUMBY)        /* bytes/disk */
#define QX_NUMDR        4                               /* drives/controller */

#define IDLE            0                               /* idle state */
#define QX_NOP          1                               /* rw, sect next */
#define QX_SEEK         2                               /* rw, track next */
#define QX_READ_ID      3                               /* rw, transfer */
#define QX_XFER         4                               /* rw, transfer */
#define CMD_COMPLETE    6                               /* set done next */

#define QXCS_V_FUNC     1                               /* function */
#define QXCS_M_FUNC     7
#define  QXCS_NOP       0                               /* no op */
#define  QXCS_RTC       1                               /* 2ms clock */
#define  QXCS_STEP_IN   2                               /* step in */
#define  QXCS_STEP_OUT  3                               /* step out */
#define  QXCS_READ_ID   4                               /* read track/sector */
#define  QXCS_READ      5                               /* read data */
#define  QXCS_WRITE     6                               /* write data */
#define  QXCS_WRDEL     7                               /* write del data */
#define QXCS_V_HD       4                               /* 0020 head down */
#define QXCS_V_IE       6                               /* 0100 intr enable */
#define QXCS_V_DONE     7                               /* 0200 done */
#define QXCS_V_DRV      8                               /* 0400 drive select */
#define QXCS_M_DRV      3
#define QXCS_V_TRK0     9                               /* 1000 track 0 */
#define QXCS_V_DD       10                              /* deleted data */
#define QXCS_V_WP       11                              /* write protect */
#define QXCS_V_NR       15                              /* not ready / error */
#define QXCS_M_ERR      077
#define QXCS_FUNC       (QXCS_M_FUNC << QXCS_V_FUNC)
#define QXCS_DRV        (QXCS_M_DRV << QXCS_V_DRV)
#define QXCS_ERR        (QXCS_M_ERR << QXCS_V_DD)
#define QXCS_DONE       (1u << QXCS_V_DONE)
#define QXCS_HD         (1u << QXCS_V_HD)
#define QXCS_IE         (1u << QXCS_V_IE)
#define QXCS_TRK0       (1u << QXCS_V_TRK0)
#define QXCS_WP         (1u << QXCS_V_WP)
#define QXCS_NR         (1u << QXCS_V_NR)
#define QXCS_ROUT       (QXCS_DONE+QXCS_IE+QXCS_HD+QXCS_ERR)
#define QXCS_RW         (QXCS_IE+QXCS_HD)
#define QXCS_GETFNC(x)  (((x) >> QXCS_V_FUNC) & QXCS_M_FUNC)
#define QXCS_GETDRV(x)  (((x) >> QXCS_V_DRV) & QXCS_M_DRV)

#define QXCS_IMP        (QXCS_ROUT+QXCS_DRV+QXCS_FUNC)

#define TRACK u3                                        /* current track */
#define SECTOR u4                                       /* current sector */
#define CALC_DA(t,s) (((t) * QX_NUMSC) + ((s) - 1)) * QX_NUMBY

int32 qx_csr = 0;                                       /* control/status */
int32 qx_dbr = 0;                                       /* data buffer */
int32 qx_drv = 0;
int32 qx_state = IDLE;                                  /* controller state */
int32 qx_stopioe = 1;                                   /* stop on error */
int32 qx_nwait = 400000/1000;                           /* (usec) nop wait time */
int32 qx_cwait = 2000/1000;                             /* (usec) rtc wait time */
int32 qx_swait = 6000/1000;                             /* (usec) seek, per track */
int32 qx_xwait = 8000/1000;                             /* (usec) sector xfer time */
uint8 qx_buf[QX_NUMBY] = { 0 };                         /* sector buffer */
int32 qx_bptr = 0;                                      /* buffer pointer */
int32 qx_enb = 1;                                       /* device enable */
int32 qx_power = -1;                                    /* device enable */

/* debugging bitmaps */
#define DBG_TRC  0x0001                                 /* trace routine calls */
#define DBG_INI  0x0002                                 /* display setup/init sequence info */
#define DBG_REG  0x0004                                 /* trace read/write registers */
#define DBG_REQ  0x0008                                 /* display transfer requests */
#define DBG_DSK  0x0010                                 /* display sim_disk activities */
#define DBG_DAT  0x0020                                 /* display transfer data */

DEBTAB qx_debug[] = {
    {"TRACE",  DBG_TRC, "trace routine calls"},
    {"INIT",   DBG_INI, "display setup/init sequence info"},
    {"REG",    DBG_REG, "trace read/write registers"},
    {"REQ",    DBG_REQ, "display transfer requests"},
    {"DISK",   DBG_DSK, "display sim_disk activities"},
    {"DATA",   DBG_DAT, "display transfer data"},
    {0}
};

static const char *qx_cmdname[] = {
    "nop", "rtc", "step+", "step-", "read id", "read", "write", "wrdel"
};

t_stat qx_rd (int32 *data, int32 PA, int32 access);
t_stat qx_wr (int32 data, int32 PA, int32 access);
t_stat qx_svc (UNIT *uptr);
t_stat qx_reset (DEVICE *dptr);
t_stat qx_boot (int32 unitno, DEVICE *dptr);
void qx_done (int32 esr_flags, int32 new_ecode);

/* QX data structures

   qx_dev       QX device descriptor
   qx_unit      QX unit list
   qx_reg       QX register list
   qx_mod       QX modifier list
*/

#define IOLN_QX         004

DIB qx_dib = {
    IOBA_AUTO, IOLN_QX, &qx_rd, &qx_wr,
    1, IVCL (QX), VEC_AUTO, { NULL }, IOLN_QX,
    };

UNIT qx_unit[] = {
    { UDATA (&qx_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF+UNIT_ROABLE, QX_SIZE) },
    { UDATA (&qx_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF+UNIT_ROABLE, QX_SIZE) },
    { UDATA (&qx_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF+UNIT_ROABLE, QX_SIZE) },
    { UDATA (&qx_svc,
             UNIT_FIX+UNIT_ATTABLE+UNIT_BUFABLE+UNIT_MUSTBUF+UNIT_ROABLE, QX_SIZE) },
    };

REG qx_reg[] = {
    { ORDATA (QXCS, qx_csr, 16) },
    { ORDATA (QXDB, qx_dbr, 16) },
    { DRDATA (STAPTR, qx_state, 3), REG_RO },
    { DRDATA (BUFPTR, qx_bptr, 7)  },
    { FLDATA (INT, IREQ (QX), INT_V_QX) },
    { FLDATA (ERR, qx_csr, QXCS_V_NR) },
    { FLDATA (IE, qx_csr, QXCS_V_IE) },
    { FLDATA (DONE, qx_csr, QXCS_V_DONE) },
    { DRDATA (NTIME, qx_nwait, 24), PV_LEFT },
    { DRDATA (CTIME, qx_cwait, 24), PV_LEFT },
    { DRDATA (STIME, qx_swait, 24), PV_LEFT },
    { DRDATA (XTIME, qx_xwait, 24), PV_LEFT },
    { FLDATA (STOP_IOE, qx_stopioe, 0) },
    { BRDATA (SBUF, qx_buf, 8, 8, QX_NUMBY) },
    { ORDATA (DEVADDR, qx_dib.ba, 32), REG_HRO },
    { ORDATA (DEVVEC, qx_dib.vec, 16), REG_HRO },
    { NULL }
    };

MTAB qx_mod[] = {
    { MTAB_XTD|MTAB_VUN, 0, "write enabled", "WRITEENABLED",
        &set_writelock, &show_writelock,   NULL, "Write enable floppy drive" },
    { MTAB_XTD|MTAB_VUN, 1, NULL, "LOCKED",
        &set_writelock, NULL,   NULL, "Write lock floppy drive" },
    { MTAB_XTD|MTAB_VDV|MTAB_VALR, 004, "ADDRESS", "ADDRESS",
      &set_addr, &show_addr, NULL },
    { MTAB_XTD|MTAB_VDV, 0, NULL, "AUTOCONFIGURE",
      &set_addr_flt, NULL, NULL },
    { MTAB_XTD|MTAB_VDV|MTAB_VALR, 0, "VECTOR", "VECTOR",
      &set_vec, &show_vec, NULL },
    { 0 }
    };

DEVICE qx_dev = {
    "QX", qx_unit, qx_reg, qx_mod,
    QX_NUMDR, 8, 20, 1, 8, 8,
    NULL, NULL, &qx_reset,
    &qx_boot, NULL, NULL,
    &qx_dib, DEV_DIS | DEV_DISABLE | DEV_QBUS | DEV_DEBUG,
    0, qx_debug
    };

/* I/O dispatch routine, I/O addresses 17777000 - 17777002

   17777000             floppy CSR
   17777002             floppy data register
*/

t_stat qx_rd (int32 *data, int32 PA, int32 access)
{
switch ((PA >> 1) & 1) {                                /* decode PA<1> */

    case 0:                                             /* QXCS */
	qx_bptr = 0;
        *data = qx_csr & QXCS_ROUT;
	if (qx_unit[qx_drv].TRACK == 0) *data |= QXCS_TRK0;
        break;

    case 1:                                             /* QXDB */
	if (QXCS_READ_ID == QXCS_GETFNC (qx_csr)) {
	    *data = qx_dbr;
	    break;
	    }
	if (access == READ) {
            qx_dbr = qx_buf[qx_bptr++] & 255;
            qx_dbr |= qx_buf[qx_bptr++] << 8;
	    }
	else if (access == READ && (PA & 1))
            qx_dbr = qx_buf[qx_bptr++] << 8;		/* byte access, odd address */

	qx_bptr %= QX_NUMBY;
        *data = qx_dbr;                                 /* return data */
        break;
        }                                               /* end switch PA */

sim_debug (DBG_REG, &qx_dev, "%06o == %06o\n", PA, *data);

return SCPE_OK;
}

/*
 * FIXME QXCS and QXDB are word oriented. Byte addressing will be treated as word addressing.
 *
 * FIXME Once [Command] enabled, the controller will not respond to any operation except
 * QXCS read until "Done".
 */
t_stat qx_wr (int32 data, int32 PA, int32 access)
{
int32 cmd;

sim_debug (DBG_REG, &qx_dev, "%06o <- %06o (%s)\n", PA, data, access == WRITEB ? "byte" : "word");

switch ((PA >> 1) & 1) {                                /* decode PA<1> */

    case 0:                                             /* QXCS */
	qx_bptr = 0;
        if (access == WRITEB) data = (PA & 1)?          /* write byte? */
            (qx_csr & 0377) | (data << 8): (qx_csr & ~0377) | data;
        if ((data & CSR_GO) && (qx_state == IDLE)) {    /* new function? */
            qx_csr = data & (QXCS_IE + QXCS_DRV + QXCS_FUNC);
            CLR_INT (QX);
            qx_drv = (qx_csr >> QXCS_V_DRV) & QXCS_M_DRV; /* reselect drive */
            cmd = QXCS_GETFNC (data);
	    sim_debug (DBG_REQ, &qx_dev, "drive %d %s cmd %s (%o) [t:s %d:%d da %o]\n",
		qx_drv, qx_csr & QXCS_IE ? "IRQ" : "PIO", qx_cmdname[cmd], cmd,
		qx_unit[qx_drv].TRACK, qx_unit[qx_drv].SECTOR,
		CALC_DA(qx_unit[qx_drv].TRACK, qx_unit[qx_drv].SECTOR));
            switch (QXCS_GETFNC (data)) {               /* case on func */

	    case QXCS_NOP:
		qx_state = QX_NOP;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_nwait);
		break;

	    case QXCS_RTC:
		qx_state = QX_NOP;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_cwait);
		break;

	    case QXCS_STEP_IN:
		qx_state = QX_SEEK;
		if (qx_unit[qx_drv].TRACK < QX_NUMTR-1)
		    qx_unit[qx_drv].TRACK++;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_swait);
		break;

	    case QXCS_STEP_OUT:
		qx_state = QX_SEEK;
		if (qx_unit[qx_drv].TRACK > 0)
		    qx_unit[qx_drv].TRACK--;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_swait);
		break;

            case QXCS_READ_ID:
		qx_unit[qx_drv].SECTOR++;
		if (qx_unit[qx_drv].SECTOR > QX_NUMSC) qx_unit[qx_drv].SECTOR = 1;
		qx_dbr = (qx_unit[qx_drv].TRACK & 255) + (qx_unit[qx_drv].SECTOR << 8);
                qx_state = QX_READ_ID;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_xwait);
                break;

            case QXCS_READ:
            case QXCS_WRITE:
            case QXCS_WRDEL:
                qx_state = QX_XFER;
                sim_activate_after_abs (&qx_unit[qx_drv], qx_xwait);
                break;
                }                                       /* end switch func */
            return SCPE_OK;
            }                                           /* end if GO */
        if ((data & QXCS_IE) == 0)
            CLR_INT (QX);
        else if ((qx_csr & (QXCS_DONE + QXCS_IE)) == QXCS_DONE)
            SET_INT (QX);
        qx_csr = (qx_csr & ~QXCS_RW) | (data & QXCS_RW);
        break;                                          /* end case QXCS */

    case 1:                                             /* QXDB */
	if (QXCS_READ_ID == QXCS_GETFNC (qx_csr))	/* ignore writes after read id */
	    break;
	if (access != WRITEC) {				/* byte = word writes */
	    qx_buf[qx_bptr++] = data;
	    qx_buf[qx_bptr++] = data >> 8;
	    }
	qx_bptr %= QX_NUMBY;
        break;                                          /* end case QXDB */
        }                                               /* end switch PA */

return SCPE_OK;
}

t_stat qx_svc (UNIT *uptr)
{
int32 i, func;
uint32 da;
uint8 *fbuf = (uint8 *) uptr->filebuf;

func = QXCS_GETFNC (qx_csr);                            /* get function */
switch (qx_state) {                                     /* case on state */

    case IDLE:                                          /* idle */
        return SCPE_IERR;                               /* done */

    case QX_SEEK:
    case QX_READ_ID:
    case QX_NOP:
	qx_done (0, 0);
	break;

    case QX_XFER:
        if ((uptr->flags & UNIT_BUF) == 0) {            /* not buffered? */
            qx_done (0, QXCS_NR);                       /* done, error */
            return IORETURN (qx_stopioe, SCPE_UNATT);
            }
        da = CALC_DA (uptr->TRACK, uptr->SECTOR);       /* get disk address */
        if (func == QXCS_READ) {                        /* read? */
            for (i = 0; i < QX_NUMBY; i++)
                qx_buf[i] = fbuf[da + i];
            }
        else {
            if (uptr->flags & UNIT_WPRT) {              /* write and locked? */
                qx_done (0, QXCS_WP);                   /* done, error */
                break;
                }
	    sim_debug (DBG_TRC, &qx_dev, "writing %o <- %06o\n", da, qx_buf[0] + (qx_buf[1] << 8));
            for (i = 0; i < QX_NUMBY; i++)              /* write */
                fbuf[da + i] = qx_buf[i];
            da = da + QX_NUMBY;
            if (da > uptr->hwmark)
                uptr->hwmark = da;
            }
        qx_done (0, 0);                                 /* done */
        break;

        }                                               /* end case state */

return SCPE_OK;
}

void qx_done (int32 esr_flags, int32 new_ecode)
{
sim_debug (DBG_TRC, &qx_dev, "done cmd %s (%s)\n", qx_cmdname[QXCS_GETFNC(qx_csr)], qx_csr & QXCS_IE ? "IRQ" : "PIO");
qx_state = IDLE;                                        /* now idle */
qx_csr = qx_csr | QXCS_DONE;                            /* set done */
if (qx_csr & QXCS_IE) SET_INT (QX);                     /* if ie, intr */
if (new_ecode > 0)                                      /* test for error */
    qx_csr = qx_csr | QXCS_NR;
return;
}

t_stat qx_reset (DEVICE *dptr)
{
qx_power = (sim_switches & SWMASK ('P'));
sim_debug (DBG_INI, &qx_dev, "reset (%d, %d)\n", qx_enb, qx_power);
qx_csr &= ~(QXCS_IE | QXCS_ERR);
if (qx_enb) {
qx_unit[0].TRACK = qx_unit[1].TRACK = 0;
qx_unit[0].SECTOR = qx_unit[1].SECTOR = QX_NUMSC;
qx_state = IDLE;                                        /* ctrl idle */
CLR_INT (QX);                                           /* clear int req */
sim_cancel (&qx_unit[1]);                               /* cancel drive 1 */
if (dptr->flags & DEV_DIS)                              /* disabled? */
    sim_cancel (&qx_unit[0]);
qx_enb = 0;
}
return auto_config (dptr->name, (dptr->flags & DEV_DIS) ? 0 : 1);
}

/* Device bootstrap */

#define BOOT_START      02000                           /* start */
#define BOOT_ENTRY      (BOOT_START + 000)              /* entry */
#define BOOT_UNIT       (BOOT_START + 010)              /* unit number */
#define BOOT_CSR        (BOOT_START + 026)              /* CSR */
#define BOOT_LEN        (sizeof (boot_rom) / sizeof (int16))

static const uint16 boot_rom[] = {
    0106417,         /* MTPS  (PC) */
    0012704, 010010, /* MOV   #010010,R4 */
    0010702,         /* MOV   PC,R2 */
    0012224,         /* MOV   (R2)+,(R4)+ */
    0105704,         /* TSTB  R4 */
    0100375,         /* BPL   000010 */
    0000137, 010022, /* JMP   @#010022 */
    0062702, 0174600,/* ADD   #003600,R2 */	// relocated entry point; make R2 point at CSR
    0111705,         /* MOVB  (PC),R5 */
    0005001,         /* CLR   R1 */
    0005012,         /* CLR   (R2) */
    0005712,         /* TST   (R2) */
    0002775,         /* BLT   000032 */
    0105204,         /* INCB  R4 */
    0002377,         /* BGE   000042 */
    0032712, 001000, /* BIT   #001000,(R2) */	// track 0?
    0001010,         /* BNE   000072 */		// yes
    0012712, 000007, /* MOV   #000007,(R2) */	// no, seek-
    0105712,         /* TSTB  (R2) */
    0100376,         /* BPL   000056 */		// wait for done
    0012703, 000001, /* MOV   #000001,R3 */
    0077301,         /* SOB   R3,000066 */
    0000760,         /* BR    000032 */
    0012712, 000025, /* MOV   #000025,(R2) */	// track 0 found; seek+
    0105712,         /* TSTB  (R2) */
    0100376,         /* BPL   000076 */
    0012703, 000001, /* MOV   #000001,R3 */
    0077301,         /* SOB   R3,000106 */
    0010203,         /* MOV   R2,R3 */
    0012712, 000031, /* MOV   #000031,(R2) */	// read id
    0105712,         /* TSTB  (R2) */
    0100376,         /* BPL   000116 */
    0005723,         /* TST   (R3)+ */
    0100742,         /* BMI   000032 */
    0122327, 000001, /* CMPB  (R3)+,#001 */	// first sector?
    0001337,         /* BNE   000032 */
    0120513,         /* CMPB  R5,(R3) */
    0001364,         /* BNE   000110 */
    0012712, 000033, /* MOV   #000033,(R2) */	// read
    0005303,         /* DEC   R3 */
    0111706,         /* MOVB  (PC),SP */
    0010100,         /* MOV   R1,R0 */
    0105712,         /* TSTB  (R2) */
    0100376,         /* BPL   000152 */
    0005712,         /* TST   (R2) */
    0100724,         /* BMI   000032 */
    0011320,         /* MOV   (R3),(R0)+ */
    0077602,         /* SOB   SP,000162 */
    0021627, 010001, /* CMP   (SP),#010001 */
    0001377,         /* BNE   000172 */
    0005007,         /* CLR   PC */
    0125252          /* CMPB  @-(R2),@-(R2) */
    };

t_stat qx_boot (int32 unitno, DEVICE *dptr)
{
size_t i;

sim_debug (DBG_INI, &qx_dev, "boot (%d, %d)\n", qx_enb, qx_power);

for (i = 0; i < BOOT_LEN; i++)
    WrMemW (BOOT_START + (2 * i), boot_rom[i]);
qx_enb = 1;
qx_reset (dptr);
cpu_set_boot (BOOT_ENTRY);
return SCPE_OK;
}
