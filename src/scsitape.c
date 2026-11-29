/*
  Hatari - scsitape.c

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  A SCSI-2 sequential-access device (a cartridge tape drive) on the SCSI
  bus, with its tape kept as host files:

    --scsi-tape 5=DIR        each regular file in DIR (sorted by name, dot
                             files skipped) is one tape file; a filemark
                             follows each. Read-only: a driver sees a
                             write-protected cartridge.
    --scsi-tape 5=DIR,rw     the same, writable: writing at tape file k
                             replaces file k and deletes the files after
                             it (as writing in the middle of a tape loses
                             what follows); new files are named
                             fileNNN.tap.
    --scsi-tape 5=FILE       one file is a one-file tape (a tar or cpio
                             archive, say): read it in the guest, or write
                             one (tar cvf /dev/tape ...) and find it in
                             FILE on the host. FILE is created if needed;
                             ,ro write-protects it.

  The drive answers INQUIRY as a removable sequential device and does
  fixed 512-byte blocks (as QIC cartridges do) until MODE SELECT sets
  another block size or variable blocks (0). READ in fixed mode returns
  whole blocks; the last block of a tape file that is not a multiple of
  the block size is padded with zeros. Reading into a filemark returns
  the blocks before it and CHECK CONDITION, sense NO SENSE with the FM
  bit and the residue in the information field; the position is then
  after the filemark, at the start of the next tape file. Reading past
  the last tape file answers BLANK CHECK (end of data).

  Commands: TEST UNIT READY, REWIND, REQUEST SENSE, READ BLOCK LIMITS,
  READ(6), WRITE(6), WRITE FILEMARKS, SPACE (blocks, filemarks, end of
  data), INQUIRY, MODE SELECT(6), MODE SENSE(6), RESERVE, RELEASE, ERASE,
  LOAD/UNLOAD, PREVENT/ALLOW MEDIUM REMOVAL. Others answer ILLEGAL REQUEST.
*/
const char ScsiTape_fileid[] = "Hatari scsitape.c";

#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include "main.h"
#include "configuration.h"
#include "hdc.h"
#include "log.h"
#include "scsitape.h"

#define ST_MAXFILES   1000
#define ST_DEFBLOCK   512

/* sense keys */
#define SK_NO_SENSE        0x0
#define SK_NOT_READY       0x2
#define SK_MEDIUM_ERROR    0x3
#define SK_ILLEGAL_REQUEST 0x5
#define SK_DATA_PROTECT    0x7
#define SK_BLANK_CHECK     0x8
#define SK_VOLUME_OVERFLOW 0xd

/* sense flags (byte 2) */
#define SF_FILEMARK  0x80
#define SF_EOM       0x40
#define SF_ILI       0x20

typedef struct
{
	bool used;
	bool isdir;              /* a folder of tape files, else one file */
	bool writable;
	char path[FILENAME_MAX];
	char *files[ST_MAXFILES];
	int nfiles;
	int file;                /* current tape file (nfiles = end of data) */
	off_t pos;               /* byte position in it */
	FILE *fp;                /* open current file */
	int fpfile;              /* which file fp is */
	bool fpwrite;            /* fp was opened for writing */
	bool writing;            /* the last data command was a write */
	unsigned blocksize;      /* 0 = variable */
	uint8_t sense_key, sense_flags, asc, ascq;
	uint32_t info;
	bool info_valid;
} TAPE;

static TAPE tapes[MAX_SCSI_DEVS];

static int st_cmp(const void *a, const void *b)
{
	return strcmp(*(char *const *)a, *(char *const *)b);
}

static void st_close(TAPE *t)
{
	if (t->fp)
		fclose(t->fp);
	t->fp = NULL;
	t->fpfile = -1;
}

static void st_freelist(TAPE *t)
{
	st_close(t);
	for (int i = 0; i < t->nfiles; i++)
		free(t->files[i]);
	t->nfiles = 0;
}

/* (Re)read a folder's tape files. */
static void st_scan(TAPE *t)
{
	DIR *d;
	struct dirent *e;
	char p[FILENAME_MAX + 256];
	struct stat st;

	st_freelist(t);
	if (!t->isdir)
	{
		t->files[0] = strdup(t->path);
		t->nfiles = 1;
		return;
	}
	d = opendir(t->path);
	if (!d)
		return;
	while ((e = readdir(d)) && t->nfiles < ST_MAXFILES)
	{
		if (e->d_name[0] == '.')
			continue;
		snprintf(p, sizeof(p), "%s/%s", t->path, e->d_name);
		if (stat(p, &st) == 0 && S_ISREG(st.st_mode))
			t->files[t->nfiles++] = strdup(p);
	}
	closedir(d);
	qsort(t->files, t->nfiles, sizeof(t->files[0]), st_cmp);
}

static off_t st_size(TAPE *t, int k)
{
	struct stat st;
	if (k < 0 || k >= t->nfiles || stat(t->files[k], &st) != 0)
		return 0;
	return st.st_size;
}

/* Open tape file k for reading or writing at t->pos. */
static FILE *st_open(TAPE *t, int k, bool write)
{
	if (t->fp && t->fpfile == k && t->fpwrite == write)
		return t->fp;
	st_close(t);
	t->fp = fopen(t->files[k], write ? "r+b" : "rb");
	if (!t->fp && write)
		t->fp = fopen(t->files[k], "w+b");
	if (t->fp)
	{
		t->fpfile = k;
		t->fpwrite = write;
	}
	return t->fp;
}

static void st_sense(TAPE *t, uint8_t key, uint8_t flags, uint8_t asc, uint8_t ascq)
{
	t->sense_key = key;
	t->sense_flags = flags;
	t->asc = asc;
	t->ascq = ascq;
	t->info_valid = false;
	t->info = 0;
}

static void st_check(SCSI_CTRLR *ctr, TAPE *t, uint8_t key, uint8_t flags, uint8_t asc, uint8_t ascq)
{
	st_sense(t, key, flags, asc, ascq);
	ctr->status = HD_STATUS_ERROR;
}

static uint8_t *st_buf(SCSI_CTRLR *ctr, int size)
{
	ctr->data_len = size;
	ctr->offset = 0;
	if (size > ctr->buffer_size)
	{
		ctr->buffer_size = size;
		ctr->buffer = realloc(ctr->buffer, size);
	}
	return ctr->buffer;
}

/* The end of a write: what follows the position is gone. */
static void st_endwrite(TAPE *t)
{
	if (!t->writing)
		return;
	t->writing = false;
	if (t->fp && t->fpwrite && t->fpfile == t->file)
	{
		fflush(t->fp);
		if (ftruncate(fileno(t->fp), t->pos) != 0)
			Log_Printf(LOG_WARN, "SCSI tape: cannot truncate %s\n", t->files[t->file]);
	}
	st_close(t);
}

static uint32_t st_get24(const uint8_t *p)
{
	return (p[0] << 16) | (p[1] << 8) | p[2];
}

static void st_put32(uint8_t *p, uint32_t v)
{
	p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}

/**
 * A slot configured as a tape drive: spec is PATH[,rw|,ro].
 */
bool ScsiTape_Init(SCSI_DEV *dev, int id, const char *spec)
{
	TAPE *t = &tapes[id];
	struct stat st;
	const char *comma = strrchr(spec, ',');
	bool rw = false, ro = false;
	size_t len = strlen(spec);

	if (comma && (strcmp(comma, ",rw") == 0 || strcmp(comma, ",ro") == 0))
	{
		rw = comma[2] == 'w';
		ro = !rw;
		len = comma - spec;
	}
	st_freelist(t);
	memset(t, 0, sizeof(*t));
	t->fpfile = -1;
	if (len >= sizeof(t->path))
		return false;
	memcpy(t->path, spec, len);
	t->path[len] = 0;

	if (stat(t->path, &st) == 0 && S_ISDIR(st.st_mode))
	{
		t->isdir = true;
		t->writable = rw && access(t->path, W_OK) == 0;
	}
	else
	{
		FILE *f = fopen(t->path, "ab");      /* create it, keep what is there */
		t->isdir = false;
		if (f)
			fclose(f);
		t->writable = !ro && access(t->path, W_OK) == 0;
		if (access(t->path, R_OK) != 0)
		{
			Log_AlertDlg(LOG_ERROR, "SCSI tape: cannot open '%s'\n", t->path);
			return false;
		}
	}
	st_scan(t);
	t->blocksize = ST_DEFBLOCK;
	t->used = true;

	memset(dev, 0, sizeof(*dev));
	dev->enabled = true;
	dev->tape = true;
	dev->scsi_version = 2;
	Log_Printf(LOG_INFO, "SCSI tape at id %d: %s, %d tape file%s%s\n", id, t->path,
	           t->nfiles, t->nfiles == 1 ? "" : "s", t->writable ? "" : ", write-protected");
	return true;
}

void ScsiTape_UnInit(void)
{
	for (int i = 0; i < MAX_SCSI_DEVS; i++)
	{
		if (!tapes[i].used)
			continue;
		st_endwrite(&tapes[i]);
		st_freelist(&tapes[i]);
		tapes[i].used = false;
	}
}

/* READ(6) */
static void st_read(SCSI_CTRLR *ctr, TAPE *t, const uint8_t *cdb)
{
	bool fixed = cdb[1] & 1, sili = cdb[1] & 2;
	uint32_t count = st_get24(cdb + 2);
	uint32_t want, got, units;
	off_t size, avail;
	uint8_t *buf;
	FILE *fp;

	if (fixed && t->blocksize == 0)
	{
		st_check(ctr, t, SK_ILLEGAL_REQUEST, 0, 0x24, 0);
		return;
	}
	st_endwrite(t);
	if (count == 0)
		return;
	if (t->file >= t->nfiles)
	{
		st_check(ctr, t, SK_BLANK_CHECK, SF_EOM, 0x00, 0x05);   /* end of data */
		t->info_valid = true;
		t->info = count;
		return;
	}
	want = fixed ? count * t->blocksize : count;
	size = st_size(t, t->file);
	avail = size > t->pos ? size - t->pos : 0;
	if (avail == 0)
	{
		/* the filemark: nothing read, now after it */
		t->file++;
		t->pos = 0;
		st_check(ctr, t, SK_NO_SENSE, SF_FILEMARK, 0x00, 0x01);
		t->info_valid = true;
		t->info = count;
		LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: read %u %s: filemark, now file %d\n",
		          count, fixed ? "blocks" : "bytes", t->file);
		return;
	}
	got = avail < want ? avail : want;
	if (fixed)                                   /* whole blocks, padded */
		got = (got + t->blocksize - 1) / t->blocksize * t->blocksize;
	buf = st_buf(ctr, got);
	memset(buf, 0, got);
	fp = st_open(t, t->file, false);
	if (!fp || fseeko(fp, t->pos, SEEK_SET) != 0
	    || fread(buf, 1, avail < got ? avail : got, fp) != (size_t)(avail < got ? avail : got))
	{
		ctr->data_len = 0;
		st_check(ctr, t, SK_MEDIUM_ERROR, 0, 0x11, 0);
		return;
	}
	t->pos += got;
	units = fixed ? got / t->blocksize : got;
	if (got < want)
	{
		if (fixed || t->pos >= size)
		{
			/* the data, then the filemark that ends this tape file */
			t->file++;
			t->pos = 0;
			st_check(ctr, t, SK_NO_SENSE, SF_FILEMARK, 0x00, 0x01);
			t->info_valid = true;
			t->info = count - units;
		}
		else if (!sili)
		{
			st_check(ctr, t, SK_NO_SENSE, SF_ILI, 0, 0);
			t->info_valid = true;
			t->info = count - units;
		}
	}
	LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: read %u %s: %u bytes from file %d%s\n", count,
	          fixed ? "blocks" : "bytes", got, ctr->status ? t->file - 1 : t->file,
	          ctr->status ? ", filemark" : "");
}

/* SPACE */
static void st_space(SCSI_CTRLR *ctr, TAPE *t, const uint8_t *cdb)
{
	int code = cdb[1] & 7;
	int32_t count = st_get24(cdb + 2);

	if (count & 0x800000)
		count -= 0x1000000;
	st_endwrite(t);
	switch (code)
	{
	case 0:                                      /* blocks */
	{
		off_t bs = t->blocksize ? t->blocksize : 512;
		if (count >= 0)
		{
			off_t size = st_size(t, t->file);
			off_t left = (size - t->pos + bs - 1) / bs;
			if (t->file >= t->nfiles)
			{
				st_check(ctr, t, SK_BLANK_CHECK, SF_EOM, 0x00, 0x05);
				return;
			}
			if (count <= left)
			{
				t->pos += count * bs;
				if (t->pos > size)
					t->pos = size;
				return;
			}
			t->file++;
			t->pos = 0;
			st_check(ctr, t, SK_NO_SENSE, SF_FILEMARK, 0x00, 0x01);
			t->info_valid = true;
			t->info = count - left;
		}
		else
		{
			off_t back = -count * bs;
			if (back <= t->pos)
			{
				t->pos -= back;
				return;
			}
			/* stops at the filemark before this tape file, on its far side */
			uint32_t moved = t->pos / bs;
			t->pos = 0;
			if (t->file == 0)
				st_check(ctr, t, SK_NO_SENSE, SF_EOM, 0x00, 0x04);  /* beginning of tape */
			else
			{
				t->file--;
				t->pos = st_size(t, t->file);
				st_check(ctr, t, SK_NO_SENSE, SF_FILEMARK, 0x00, 0x01);
			}
			t->info_valid = true;
			t->info = -count - moved;
		}
		return;
	}
	case 1:                                      /* filemarks */
		if (count >= 0)
		{
			if (t->file + count > t->nfiles)
			{
				int done = t->nfiles - t->file;
				t->file = t->nfiles;
				t->pos = 0;
				st_check(ctr, t, SK_BLANK_CHECK, SF_EOM, 0x00, 0x05);
				t->info_valid = true;
				t->info = count - done;
				return;
			}
			t->file += count;
			t->pos = 0;
		}
		else
		{
			/* back over -count filemarks: to the end of an earlier file */
			int k = t->file + count;
			if (k < 0)
			{
				t->file = 0;
				t->pos = 0;
				st_check(ctr, t, SK_NO_SENSE, SF_EOM, 0x00, 0x04);
				return;
			}
			t->file = k;
			t->pos = st_size(t, k);
		}
		return;
	case 3:                                      /* end of data */
		t->file = t->nfiles;
		t->pos = 0;
		return;
	default:
		st_check(ctr, t, SK_ILLEGAL_REQUEST, 0, 0x24, 0);
	}
}

/* Start writing at the position: the tape files after it are gone. */
static bool st_startwrite(SCSI_CTRLR *ctr, TAPE *t)
{
	if (!t->writable)
	{
		st_check(ctr, t, SK_DATA_PROTECT, 0, 0x27, 0);
		return false;
	}
	if (t->writing)
		return true;
	if (!t->isdir && t->file > 0)
	{
		st_check(ctr, t, SK_VOLUME_OVERFLOW, SF_EOM, 0x00, 0x02);   /* one-file tape */
		return false;
	}
	if (t->file >= t->nfiles)
	{
		char p[FILENAME_MAX + 32];
		if (t->nfiles >= ST_MAXFILES)
		{
			st_check(ctr, t, SK_VOLUME_OVERFLOW, SF_EOM, 0x00, 0x02);
			return false;
		}
		/* a name that sorts after all the others */
		snprintf(p, sizeof(p), "%s/file%03d.tap", t->path, t->nfiles);
		for (int n = t->nfiles; t->nfiles && strcmp(p, t->files[t->nfiles - 1]) <= 0; n++)
			snprintf(p, sizeof(p), "%s/file%03d-%d.tap", t->path, t->nfiles, n);
		t->files[t->nfiles++] = strdup(p);
		t->file = t->nfiles - 1;
		t->pos = 0;
	}
	if (t->isdir)
	{
		for (int k = t->file + 1; k < t->nfiles; k++)
		{
			if (unlink(t->files[k]) != 0)
				Log_Printf(LOG_WARN, "SCSI tape: cannot remove %s\n", t->files[k]);
			free(t->files[k]);
		}
		t->nfiles = t->file + 1;
	}
	if (!st_open(t, t->file, true))
	{
		st_check(ctr, t, SK_MEDIUM_ERROR, 0, 0x0c, 0);
		return false;
	}
	t->writing = true;
	return true;
}

/**
 * How much data a command sends to the drive (and which way the data
 * goes: 1 out, -1 in, 0 none), for the NCR5380 bus emulation.
 */
int ScsiTape_DataOutLen(int id, const uint8_t *cdb, int *direction)
{
	TAPE *t = &tapes[id & 7];
	switch (cdb[0])
	{
	case 0x0a:                                   /* WRITE(6) */
	{
		uint32_t n = st_get24(cdb + 2);
		unsigned bs = t->blocksize ? t->blocksize : 512;
		*direction = 1;
		return (cdb[1] & 1) ? n * bs : n;
	}
	case 0x15:                                   /* MODE SELECT(6) */
		*direction = 1;
		return cdb[4];
	case 0x03: case 0x05: case 0x08: case 0x12: case 0x1a:
		*direction = -1;
		return 0;                                /* the command decides */
	default:
		*direction = 0;
		return 0;
	}
}

/**
 * A command packet for the drive is complete. IN commands fill the
 * response here; OUT commands only size the buffer, ScsiTape_DataOut()
 * runs when the data has arrived.
 */
void ScsiTape_EmulateCommand(SCSI_CTRLR *ctr)
{
	TAPE *t = &tapes[ctr->target];
	const uint8_t *cdb = ctr->command;
	int lun = cdb[1] >> 5;
	uint8_t *buf;
	int n;

	ctr->status = HD_STATUS_OK;
	ctr->data_len = 0;

	if (cdb[0] != 0x03)
		st_sense(t, SK_NO_SENSE, 0, 0, 0);       /* sense is for the last command */

	if (lun != 0 && cdb[0] != 0x12 && cdb[0] != 0x03)
	{
		st_check(ctr, t, SK_ILLEGAL_REQUEST, 0, 0x25, 0);
		return;
	}

	switch (cdb[0])
	{
	case 0x00:                                   /* TEST UNIT READY */
		break;

	case 0x01:                                   /* REWIND */
		st_endwrite(t);
		t->file = 0;
		t->pos = 0;
		break;

	case 0x03:                                   /* REQUEST SENSE */
		n = cdb[4] ? cdb[4] : 4;
		buf = st_buf(ctr, n);
		memset(buf, 0, n);
		if (n <= 4 && cdb[4] == 0)
		{
			/* non-extended sense */
			buf[0] = t->sense_key ? 0x04 : 0;
			break;
		}
		{
			uint8_t s[18] = { 0 };
			s[0] = 0x70 | (t->info_valid ? 0x80 : 0);
			s[2] = t->sense_flags | t->sense_key;
			st_put32(s + 3, t->info);
			s[7] = 10;
			s[12] = t->asc;
			s[13] = t->ascq;
			memcpy(buf, s, n < 18 ? n : 18);
		}
		LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: sense key %x flags %02x asc %02x/%02x info %u\n",
		          t->sense_key, t->sense_flags, t->asc, t->ascq, t->info);
		st_sense(t, SK_NO_SENSE, 0, 0, 0);
		break;

	case 0x05:                                   /* READ BLOCK LIMITS */
		buf = st_buf(ctr, 6);
		buf[0] = 0;
		buf[1] = 0x00; buf[2] = 0xfc; buf[3] = 0x00;   /* max 64512 */
		buf[4] = 0x00; buf[5] = 0x01;                  /* min 1 */
		break;

	case 0x08:                                   /* READ(6) */
		st_read(ctr, t, cdb);
		break;

	case 0x0a:                                   /* WRITE(6): the data follows */
	{
		uint32_t count = st_get24(cdb + 2);
		if ((cdb[1] & 1) && t->blocksize == 0)
		{
			st_check(ctr, t, SK_ILLEGAL_REQUEST, 0, 0x24, 0);
			break;
		}
		if (count == 0)
			break;
		if (!st_startwrite(ctr, t))
			break;
		st_buf(ctr, (cdb[1] & 1) ? count * t->blocksize : count);
		break;
	}

	case 0x10:                                   /* WRITE FILEMARKS */
	{
		uint32_t count = st_get24(cdb + 2);
		if (count == 0)
		{
			st_endwrite(t);
			break;
		}
		if (!t->isdir)
		{
			/* a one-file tape: the first filemark ends the file, more
			 * (drivers write two at close) change nothing */
			if (t->file == 0 && !t->writing && !st_startwrite(ctr, t))
				break;
			st_endwrite(t);
			t->file = 1;
			t->pos = 0;
			break;
		}
		if (!t->writing && !st_startwrite(ctr, t))
			break;
		st_endwrite(t);
		/* the first ends the file being written, the others are empty files */
		t->file++;
		t->pos = 0;
		while (--count > 0 && st_startwrite(ctr, t))
		{
			st_endwrite(t);
			t->file++;
		}
		break;
	}

	case 0x11:                                   /* SPACE */
		st_space(ctr, t, cdb);
		break;

	case 0x12:                                   /* INQUIRY */
	{
		static const uint8_t inq[36] =
		{
			0x01, 0x80, 0x02, 0x02, 0x1f, 0x00, 0x00, 0x00,   /* removable sequential */
			'H','A','T','A','R','I',' ',' ',
			'S','C','S','I',' ','T','A','P','E',' ',' ',' ',' ',' ',' ',' ',
			'1','.','0',' '
		};
		n = cdb[4];
		buf = st_buf(ctr, n);
		memset(buf, 0, n);
		memcpy(buf, inq, n < 36 ? n : 36);
		if (lun != 0 && n > 0)
			buf[0] = 0x7f;
		break;
	}

	case 0x15:                                   /* MODE SELECT(6): the data follows */
		st_buf(ctr, cdb[4]);
		break;

	case 0x1a:                                   /* MODE SENSE(6) */
	{
		uint8_t m[12] = { 0 };
		m[0] = 11;                                   /* mode data length */
		m[2] = 0x10 | (t->writable ? 0 : 0x80);      /* buffered mode, write protect */
		m[3] = 8;                                    /* block descriptor */
		m[4] = 0x10;                                 /* QIC-150 density */
		m[9] = t->blocksize >> 16;
		m[10] = t->blocksize >> 8;
		m[11] = t->blocksize;
		n = cdb[4];
		buf = st_buf(ctr, n);
		memset(buf, 0, n);
		memcpy(buf, m, n < 12 ? n : 12);
		break;
	}

	case 0x19:                                   /* ERASE: from here to the end */
		if (!st_startwrite(ctr, t))
			break;
		st_endwrite(t);
		break;

	case 0x1b:                                   /* LOAD/UNLOAD */
		st_endwrite(t);
		if (cdb[4] & 1)
			st_scan(t);                          /* a load sees the files anew */
		t->file = 0;
		t->pos = 0;
		break;

	case 0x16:                                   /* RESERVE */
	case 0x17:                                   /* RELEASE */
	case 0x1e:                                   /* PREVENT/ALLOW MEDIUM REMOVAL */
		break;

	default:
		LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: unsupported command 0x%02x\n", cdb[0]);
		st_check(ctr, t, SK_ILLEGAL_REQUEST, 0, 0x20, 0);
		break;
	}
	LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: cmd %02x %02x %02x %02x %02x %02x -> status %d, %d bytes, file %d pos %lld\n",
	          cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5], ctr->status, ctr->data_len,
	          t->file, (long long)t->pos);
}

/**
 * The DATA OUT phase of WRITE or MODE SELECT has completed.
 */
void ScsiTape_DataOut(SCSI_CTRLR *ctr)
{
	TAPE *t = &tapes[ctr->target];

	if (ctr->command[0] == 0x15)
	{
		/* header (4), then a block descriptor (8): its block length */
		if (ctr->data_len >= 12 && ctr->buffer[3] >= 8)
		{
			t->blocksize = st_get24(ctr->buffer + 9);
			LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: block size %u\n", t->blocksize);
		}
		return;
	}
	if (ctr->command[0] != 0x0a || !t->writing || !t->fp)
		return;
	if (fseeko(t->fp, t->pos, SEEK_SET) != 0
	    || fwrite(ctr->buffer, 1, ctr->data_len, t->fp) != (size_t)ctr->data_len)
	{
		Log_Printf(LOG_ERROR, "SCSI tape: write to %s failed\n", t->files[t->file]);
		ctr->status = HD_STATUS_ERROR;
		st_sense(t, SK_MEDIUM_ERROR, 0, 0x0c, 0);
		return;
	}
	t->pos += ctr->data_len;
	LOG_TRACE(TRACE_SCSI_CMD, "SCSI tape: wrote %d bytes to file %d\n", ctr->data_len, t->file);
}
