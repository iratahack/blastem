/*
 Mega EverDrive (EDMD) cartridge model.

 Copyright 2026. This file is part of BlastEm.
 BlastEm is free software distributed under the terms of the GNU General Public License version 3 or greater. See COPYING for full license text.

 The register model follows the EDMD OS sources (the C port of MDOSV1.BIN: hybrid/boot.s,
 c/boot.c and its test harness test/emutest.py):

 Boot mode (power on, and reset when the game was started with "reset to menu"):
   000000-07FFFF  boot ROM. Built here, since the real one is not available: header,
                  the descriptor the OS reads at 0x200 (font, USB callbacks), the version
                  words at 0x1A0-0x1A7, interrupt thunks into the OS entry table, the 8x8
                  font and the loader stub. The loader stub copies MDOS.BIN, which the
                  emulator stages at 0x10000 (high level emulation of the SD/FAT part of
                  the real boot loader), to work RAM at 0xFF0000 and jumps to its entry.
   080000-08000F  register file: +0 index, +2 data of register [index], +4 system control,
                  +6 status (busy flag, always ready here)
                    reg 0  SPI data: a write clocks 8 or 16 bits, a read returns the last
                           received bits (and clocks 0xFF/0xFFFF in auto-read mode)
                    reg 1  SD control: bit 0 chip select high, bit 2 16-bit transfers,
                           bit 3 auto-read
                    reg 3  flash bank (1 MB) shown in the 0x200000 window
                    reg 4  control: bits 0-2 game type, bit 3 start game, bit 4 ROM above
                           2 MB, bit 5 region override (reg 6 on the version port),
                           bit 6 reset returns to the menu
                    reg 6  region override value, reg 7 CPLD version
   100000-13FFFF  cart RAM: 128 KB, 8-bit, on the odd addresses (the OS keeps its settings
                  at the top, and a game's save RAM is the first 32 KB)
   200000-2FFFFF  1 MB window into the 8 MB flash. Program: 0x2400 to 0x200AAA, then two
                  words. Erase: unlock sequence ending in 0x0008 at 0x200AAA, then 0x3000
                  to each 8 KB sector.
 Game mode (written by the OS through reg 4, which then jumps to the game's reset vector):
   flash at 000000-3FFFFF, save RAM at 200000 for ROMs up to 2 MB (bigger ROMs switch it in
   with 0xA130F1 bit 0), and the SSF mapper (0xA130F2-0xA130FE, 512 KB banks) for type SSF.

 The SD card is an SDHC card in SPI mode, backed by the image file: reads and writes go
 straight to the file. Flash and cart RAM persist in the save directory.
*/
#define _FILE_OFFSET_BITS 64
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "genesis.h"
#include "edmd.h"
#include "util.h"
#include "paths.h"
#include "blastem.h"
#include "romdb.h"
#include "io.h"
#include "edmd_font.h"

#define SLOT_SIZE      0x80000
#define NUM_SLOTS      8
#define BOOT_ROM_SIZE  SLOT_SIZE
#define BOOT_FONT      0x1000
#define BOOT_DESC      0x200
#define BOOT_STATUS    0x2F0
#define BOOT_CODE      0x300
#define BOOT_OS        0x10000
#define BOOT_OS_MAX    0x10000
#define FLASH_SIZE     (8 * 1024 * 1024)
#define FLASH_SECTOR   0x2000
#define CART_RAM_SIZE  0x20000
#define GAME_SRAM_SIZE 0x8000
#define SECTOR_SIZE    512

enum {
	REG_SPI,
	REG_SD,
	REG_2,
	REG_BANK,
	REG_CTRL,
	REG_5,
	REG_REGION,
	REG_CPLD,
	NUM_REGS
};

#define SD_CS_HIGH   0x01
#define SD_16BIT     0x04
#define SD_AUTO_READ 0x08

#define CTRL_TYPE_MASK     0x07
#define CTRL_GAME          0x08
#define CTRL_BIG           0x10
#define CTRL_REGION        0x20
#define CTRL_MENU_ON_RESET 0x40

#define TYPE_GENESIS 1
#define TYPE_SMS     2
#define TYPE_SSF     3
#define TYPE_CD_BIOS 4

#define CPLD_VERSION 1

//boot loader status word in the boot ROM, read by the loader stub
enum {
	BOOT_OK,
	BOOT_NO_CARD,
	BOOT_NO_FAT,
	BOOT_NO_OS,
	BOOT_IO_ERROR,
	BOOT_NO_OS_FILE
};

enum {
	SD_IDLE,
	SD_READ,
	SD_WRITE_TOKEN,
	SD_WRITE_DATA,
	SD_BUSY
};

#define SD_READ_BLOCK (1 + 1 + SECTOR_SIZE + 2) //Nac gap, token, data, CRC

typedef struct {
	uint32_t lba;
	uint16_t pos;
	uint8_t  cmd[6];
	uint8_t  cmd_len;
	uint8_t  resp[8];
	uint8_t  resp_len;
	uint8_t  resp_pos;
	uint8_t  state;
	uint8_t  after_busy;
	uint8_t  busy;
	uint8_t  multi;
	uint8_t  app_cmd;
	uint8_t  idle;
	uint8_t  block[SD_READ_BLOCK];
} sd_card;

struct edmd_state {
	FILE     *sd;
	char     *sd_path;
	char     *os_path;       //MDOS.BIN from the host instead of the card, or NULL
	uint64_t sd_size;
	uint8_t  *boot_rom;
	uint8_t  *flash;
	uint8_t  *cart_ram;
	uint16_t regs[NUM_REGS];
	uint16_t index;
	uint16_t sysctl;
	uint16_t latch;
	uint8_t  ssf_banks[NUM_SLOTS];
	uint8_t  game_mode;
	uint8_t  sram_enabled;
	uint8_t  prog_pending;
	uint8_t  erase_armed;
	uint8_t  flash_dirty;
	uint8_t  sd_read_only;
	uint8_t  io_game;        //the IO ports are set up for the game in flash, not the OS
	sd_card  card;
};

static char *pending_sd_path;
static char *pending_os_path;

/*
 Boot ROM code at BOOT_CODE (hand assembled, m68k-elf-as -m68000):
 0x300 reset:  move.w #0x2700,sr; TMSS "SEGA" write if the version port says so
               bsr.w vdpinit
               move.w (0x2F0).w,d0; bne error
               lea 0x10000,a0; lea 0xFF0000,a1; move.w #0x3FFF,d1
               1: move.l (a0)+,(a1)+; dbra d1,1b      copy MDOS.BIN (64 KB)
               move.b #3,0xFF0012                     SD card type: SDHC (block addressed)
               movea.l 0xFF0000,a0; jmp (a0)          OS entry (0xFF0820)
       error:  display on, background red, bra.s *
 0x380 int_ext: move.l a1,-(sp); movea.l 0xFF000C,a1; jmp (a1)   level 2 -> OS table[3]
 0x390 int_h:   move.l a1,-(sp); movea.l 0xFF0004,a1; jmp (a1)   level 4 -> OS table[1]
 0x3A0 int_v:   move.l a1,-(sp); movea.l 0xFF0008,a1; jmp (a1)   level 6 -> OS table[2]
       (the OS's interrupt stubs pop a1 after the registers they pushed)
 0x3B0 usb_probe: moveq #1,d0; rts      nonzero: no USB link
 0x3B8 rx_byte:   moveq #0,d0; rts
 0x3C0 rx_ready:  moveq #1,d0; rts      nonzero: no byte waiting
 0x3C8 hang:      bra.s *               other exceptions
 0x3D0 vdpinit: what the real boot loader leaves set up for the OS, whose own VDP init
               only writes registers 15, 16, 0 and 1:
               all 19 VDP registers from the table at 0x428, Mode 5 first (registers above
               0x0A can't be written in Mode 4): display off, plane A 0xC000, plane B 0xE000,
               window 0xB000, sprites 0xB800, H scroll 0xBC00, H40, auto increment 2.
               VRAM, CRAM and VSRAM cleared (BlastEm starts them random).
               Port 1 TH an output (0xA10009 and 0xA10003 = 0x40): the OS only does that
               after its first "press any key", and A/Start can't be read without it.
               rts
 0x428 vdp_regs: 8004 8104 8230 832C 8407 855C 8600 8700 8800 8900 8AFF 8B00 8C81 8D2F
               8E00 8F02 9011 9100 9200
*/
static const uint8_t boot_code[] = {
	0x46, 0xFC, 0x27, 0x00, 0x10, 0x39, 0x00, 0xA1, 0x00, 0x01, 0x02, 0x00, 0x00, 0x0F, 0x67, 0x0A,
	0x23, 0xFC, 0x53, 0x45, 0x47, 0x41, 0x00, 0xA1, 0x40, 0x00, 0x61, 0x00, 0x00, 0xB4, 0x30, 0x38,
	0x02, 0xF0, 0x66, 0x26, 0x41, 0xF9, 0x00, 0x01, 0x00, 0x00, 0x43, 0xF9, 0x00, 0xFF, 0x00, 0x00,
	0x32, 0x3C, 0x3F, 0xFF, 0x22, 0xD8, 0x51, 0xC9, 0xFF, 0xFC, 0x13, 0xFC, 0x00, 0x03, 0x00, 0xFF,
	0x00, 0x12, 0x20, 0x79, 0x00, 0xFF, 0x00, 0x00, 0x4E, 0xD0, 0x41, 0xF9, 0x00, 0xC0, 0x00, 0x04,
	0x30, 0xBC, 0x81, 0x44, 0x30, 0xBC, 0x87, 0x00, 0x20, 0xBC, 0xC0, 0x00, 0x00, 0x00, 0x33, 0xFC,
	0x00, 0x0E, 0x00, 0xC0, 0x00, 0x00, 0x60, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x2F, 0x09, 0x22, 0x79, 0x00, 0xFF, 0x00, 0x0C, 0x4E, 0xD1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x2F, 0x09, 0x22, 0x79, 0x00, 0xFF, 0x00, 0x04, 0x4E, 0xD1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x2F, 0x09, 0x22, 0x79, 0x00, 0xFF, 0x00, 0x08, 0x4E, 0xD1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x70, 0x01, 0x4E, 0x75, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x4E, 0x75, 0x00, 0x00, 0x00, 0x00,
	0x70, 0x01, 0x4E, 0x75, 0x00, 0x00, 0x00, 0x00, 0x60, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x41, 0xF9, 0x00, 0xC0, 0x00, 0x04, 0x43, 0xF9, 0x00, 0xC0, 0x00, 0x00, 0x45, 0xFA, 0x00, 0x4A,
	0x72, 0x12, 0x30, 0x9A, 0x51, 0xC9, 0xFF, 0xFC, 0x70, 0x00, 0x20, 0xBC, 0x40, 0x00, 0x00, 0x00,
	0x32, 0x3C, 0x3F, 0xFF, 0x22, 0x80, 0x51, 0xC9, 0xFF, 0xFC, 0x20, 0xBC, 0xC0, 0x00, 0x00, 0x00,
	0x72, 0x1F, 0x22, 0x80, 0x51, 0xC9, 0xFF, 0xFC, 0x20, 0xBC, 0x40, 0x00, 0x00, 0x10, 0x72, 0x13,
	0x22, 0x80, 0x51, 0xC9, 0xFF, 0xFC, 0x13, 0xFC, 0x00, 0x40, 0x00, 0xA1, 0x00, 0x09, 0x13, 0xFC,
	0x00, 0x40, 0x00, 0xA1, 0x00, 0x03, 0x4E, 0x75, 0x80, 0x04, 0x81, 0x04, 0x82, 0x30, 0x83, 0x2C,
	0x84, 0x07, 0x85, 0x5C, 0x86, 0x00, 0x87, 0x00, 0x88, 0x00, 0x89, 0x00, 0x8A, 0xFF, 0x8B, 0x00,
	0x8C, 0x81, 0x8D, 0x2F, 0x8E, 0x00, 0x8F, 0x02, 0x90, 0x11, 0x91, 0x00, 0x92, 0x00, 0x00, 0x00,
};
#define BOOT_INT_EXT   0x380
#define BOOT_INT_H     0x390
#define BOOT_INT_V     0x3A0
#define BOOT_USB_PROBE 0x3B0
#define BOOT_RX_BYTE   0x3B8
#define BOOT_RX_READY  0x3C0
#define BOOT_HANG      0x3C8

static const char boot_serial[] = "BT EDMDBOOT-00";

static void put_u16be(uint8_t *dst, uint16_t value)
{
	dst[0] = value >> 8;
	dst[1] = value;
}

static void put_u32be(uint8_t *dst, uint32_t value)
{
	put_u16be(dst, value >> 16);
	put_u16be(dst + 2, value);
}

static void put_str(uint8_t *dst, const char *src, uint32_t len)
{
	memset(dst, ' ', len);
	memcpy(dst, src, strlen(src) < len ? strlen(src) : len);
}

static uint16_t le16(const uint8_t *src)
{
	return src[0] | src[1] << 8;
}

static uint32_t le32(const uint8_t *src)
{
	return le16(src) | (uint32_t)le16(src + 2) << 16;
}

//Builds the boot ROM in big endian byte order (it gets byteswapped with the rest of the cart)
static uint8_t *build_boot_rom(void)
{
	uint8_t *rom = aligned_calloc(1, BOOT_ROM_SIZE, 16);
	memset(rom + BOOT_OS, 0xFF, BOOT_ROM_SIZE - BOOT_OS);
	put_u32be(rom, 0);
	put_u32be(rom + 4, BOOT_CODE);
	for (uint32_t vector = 8; vector < 0x100; vector += 4)
	{
		uint32_t target = BOOT_HANG;
		switch (vector)
		{
		case 0x68: target = BOOT_INT_EXT; break;
		case 0x70: target = BOOT_INT_H; break;
		case 0x78: target = BOOT_INT_V; break;
		}
		put_u32be(rom + vector, target);
	}
	put_str(rom + 0x100, "SEGA MEGA DRIVE", 16);
	put_str(rom + 0x110, "(C)EDMD 2026.DEC", 16);
	put_str(rom + 0x120, "EDMD BOOT LOADER", 48);
	put_str(rom + 0x150, "EDMD BOOT LOADER", 48);
	put_str(rom + 0x180, boot_serial, 14);
	put_str(rom + 0x190, "J", 16);
	//0x1A0-0x1A7 hold the boot ROM version and its FAT build date and time, the OS
	//shows the date and time in Device Info
	put_u16be(rom + 0x1A0, 1);
	put_u16be(rom + 0x1A2, 0);
	put_u16be(rom + 0x1A4, (2026 - 1980) << 9 | 12 << 5 | 17);
	put_u16be(rom + 0x1A6, 0);
	put_str(rom + 0x1A8, "", 0x1F0 - 0x1A8);
	put_str(rom + 0x1F0, "JUE", 16);

	//descriptor the OS reads at 0x200
	put_u32be(rom + BOOT_DESC, BOOT_FONT);           //font tiles
	put_u32be(rom + BOOT_DESC + 4, 0);               //vector table to copy to 0xFF0020
	put_u16be(rom + BOOT_DESC + 10, 0);              //... and its size: nothing to copy
	put_u32be(rom + BOOT_DESC + 12, BOOT_HANG);      //USB loader entry
	put_u32be(rom + BOOT_DESC + 16, BOOT_USB_PROBE);
	put_u32be(rom + BOOT_DESC + 20, BOOT_RX_BYTE);
	put_u32be(rom + BOOT_DESC + 24, BOOT_RX_READY);
	put_u16be(rom + BOOT_STATUS, BOOT_NO_OS);
	memcpy(rom + BOOT_CODE, boot_code, sizeof(boot_code));

	//font: 1bpp glyphs to 4bpp tiles, ink in colour 15
	uint8_t *tile = rom + BOOT_FONT;
	for (uint32_t i = 0; i < sizeof(edmd_font); i++)
	{
		uint8_t row = edmd_font[i];
		for (int pixel = 0; pixel < 8; pixel += 2, row <<= 2)
		{
			*(tile++) = (row & 0x80 ? 0xF0 : 0) | (row & 0x40 ? 0x0F : 0);
		}
	}
	return rom;
}

uint8_t edmd_load_media(const char *sd_image_path, const char *os_path, system_media *media)
{
	FILE *f = fopen(sd_image_path, "rb");
	if (!f) {
		return 0;
	}
	fclose(f);
	free(pending_sd_path);
	pending_sd_path = strdup(sd_image_path);
	free(pending_os_path);
	pending_os_path = os_path ? strdup(os_path) : NULL;
	memset(media, 0, sizeof(*media));
	media->buffer = build_boot_rom();
	media->size = BOOT_ROM_SIZE;
	media->type = MEDIA_CART;
	media->orig_path = strdup(sd_image_path);
	media->dir = path_dirname(sd_image_path);
	media->name = basename_no_extension(sd_image_path);
	media->extension = path_extension(sd_image_path);
	return 1;
}

uint8_t edmd_detect(uint8_t *rom, uint32_t rom_size)
{
	return pending_sd_path && rom_size == BOOT_ROM_SIZE && !memcmp(rom + 0x180, boot_serial, sizeof(boot_serial) - 1)
		&& !memcmp(rom + BOOT_CODE, boot_code, sizeof(boot_code));
}

static edmd_state *get_edmd(void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	return gen->edmd;
}

/* ---- SD card ---- */

static uint8_t sd_seek(edmd_state *e, uint64_t offset)
{
#ifdef _WIN32
	return !_fseeki64(e->sd, offset, SEEK_SET);
#else
	return !fseeko(e->sd, offset, SEEK_SET);
#endif
}

static uint8_t sd_read_sector(edmd_state *e, uint32_t lba, uint8_t *dst)
{
	uint64_t offset = (uint64_t)lba * SECTOR_SIZE;
	if (offset + SECTOR_SIZE > e->sd_size || !sd_seek(e, offset) || fread(dst, 1, SECTOR_SIZE, e->sd) != SECTOR_SIZE) {
		memset(dst, 0, SECTOR_SIZE);
		return 0;
	}
	return 1;
}

static void sd_write_sector(edmd_state *e, uint32_t lba, const uint8_t *src)
{
	uint64_t offset = (uint64_t)lba * SECTOR_SIZE;
	if (e->sd_read_only || offset + SECTOR_SIZE > e->sd_size) {
		return;
	}
	if (!sd_seek(e, offset) || fwrite(src, 1, SECTOR_SIZE, e->sd) != SECTOR_SIZE) {
		warning("EDMD: failed to write sector %u of SD card image %s\n", lba, e->sd_path);
	}
	fflush(e->sd);
}

static void sd_respond(sd_card *card, const uint8_t *resp, uint8_t len)
{
	//one byte of NCR before the response
	card->resp[0] = 0xFF;
	memcpy(card->resp + 1, resp, len);
	card->resp_len = len + 1;
	card->resp_pos = 0;
}

static void sd_respond_r1(sd_card *card, uint8_t r1)
{
	sd_respond(card, &r1, 1);
}

static void sd_load_read_block(edmd_state *e)
{
	sd_card *card = &e->card;
	card->block[0] = 0xFF;
	card->block[1] = 0xFE;
	sd_read_sector(e, card->lba, card->block + 2);
	card->block[SD_READ_BLOCK - 2] = card->block[SD_READ_BLOCK - 1] = 0;
	card->pos = 0;
}

static void sd_command(edmd_state *e)
{
	sd_card *card = &e->card;
	uint8_t cmd = card->cmd[0] & 0x3F;
	uint32_t arg = (uint32_t)card->cmd[1] << 24 | card->cmd[2] << 16 | card->cmd[3] << 8 | card->cmd[4];
	uint8_t r1 = card->idle;
	if (card->app_cmd) {
		card->app_cmd = 0;
		if (cmd == 41) {
			card->idle = 0;
			sd_respond_r1(card, 0);
			return;
		}
	}
	switch (cmd)
	{
	case 0:
		card->state = SD_IDLE;
		card->idle = 1;
		sd_respond_r1(card, 1);
		break;
	case 8: {
		uint8_t resp[] = {r1, 0, 0, (arg >> 8) & 0xF, arg};
		sd_respond(card, resp, sizeof(resp));
		break;
	}
	case 12: {
		//stuff byte, then R1
		uint8_t resp[] = {0xFF, r1};
		card->state = SD_IDLE;
		sd_respond(card, resp, sizeof(resp));
		break;
	}
	case 16:
		sd_respond_r1(card, r1);
		break;
	case 17:
	case 18:
		card->multi = cmd == 18;
		card->lba = arg;
		card->state = SD_READ;
		sd_load_read_block(e);
		sd_respond_r1(card, r1);
		break;
	case 24:
	case 25:
		card->multi = cmd == 25;
		card->lba = arg;
		card->state = SD_WRITE_TOKEN;
		sd_respond_r1(card, r1);
		break;
	case 55:
		card->app_cmd = 1;
		sd_respond_r1(card, r1);
		break;
	case 58: {
		//OCR: powered up, SDHC
		uint8_t resp[] = {r1, 0xC0, 0xFF, 0x80, 0};
		sd_respond(card, resp, sizeof(resp));
		break;
	}
	default:
		sd_respond_r1(card, r1 | 0x04);
		break;
	}
}

static uint8_t sd_output(edmd_state *e)
{
	sd_card *card = &e->card;
	if (card->resp_pos < card->resp_len) {
		return card->resp[card->resp_pos++];
	}
	switch (card->state)
	{
	case SD_READ: {
		uint8_t value = card->block[card->pos++];
		if (card->pos == SD_READ_BLOCK) {
			if (card->multi) {
				card->lba++;
				sd_load_read_block(e);
			} else {
				card->state = SD_IDLE;
			}
		}
		return value;
	}
	case SD_BUSY:
		if (card->busy) {
			card->busy--;
			return 0;
		}
		card->state = card->after_busy;
		return 0xFF;
	default:
		return 0xFF;
	}
}

static uint8_t sd_xfer(edmd_state *e, uint8_t in)
{
	sd_card *card = &e->card;
	if (e->regs[REG_SD] & SD_CS_HIGH) {
		return 0xFF;
	}
	//the byte shifted out was decided before this one came in
	uint8_t out = sd_output(e);
	switch (card->state)
	{
	case SD_WRITE_TOKEN:
		if (in == 0xFE || (in == 0xFC && card->multi)) {
			card->state = SD_WRITE_DATA;
			card->pos = 0;
		} else if (in == 0xFD && card->multi) {
			card->state = SD_BUSY;
			card->busy = 3;
			card->after_busy = SD_IDLE;
		}
		return out;
	case SD_WRITE_DATA:
		card->block[card->pos++] = in;
		if (card->pos == SECTOR_SIZE + 2) {
			sd_write_sector(e, card->lba++, card->block);
			//data accepted, then busy for a bit
			card->resp[0] = 0x05;
			card->resp_len = 1;
			card->resp_pos = 0;
			card->state = SD_BUSY;
			card->busy = 3;
			card->after_busy = card->multi ? SD_WRITE_TOKEN : SD_IDLE;
		}
		return out;
	case SD_BUSY:
		return out;
	}
	if (!card->cmd_len) {
		if ((in & 0xC0) == 0x40) {
			card->cmd[card->cmd_len++] = in;
		}
	} else {
		card->cmd[card->cmd_len++] = in;
		if (card->cmd_len == sizeof(card->cmd)) {
			card->cmd_len = 0;
			sd_command(e);
		}
	}
	return out;
}

static void spi_write(edmd_state *e, uint16_t value)
{
	if (e->regs[REG_SD] & SD_16BIT) {
		uint8_t high = sd_xfer(e, value >> 8);
		e->latch = high << 8 | sd_xfer(e, value);
	} else {
		e->latch = 0xFF00 | sd_xfer(e, value);
	}
}

static uint16_t spi_read(edmd_state *e)
{
	uint16_t value = e->latch;
	if (e->regs[REG_SD] & SD_AUTO_READ) {
		spi_write(e, 0xFFFF);
	}
	return value;
}

/* ---- memory map ---- */

static void update_map(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	m68k_context *m68k = gen->m68k;
	uint16_t ctrl = e->regs[REG_CTRL];
	for (int slot = 0; slot < NUM_SLOTS; slot++)
	{
		uint8_t *ptr = NULL;
		if (e->game_mode) {
			uint8_t type = ctrl & CTRL_TYPE_MASK;
			uint8_t sram = type == TYPE_SSF || (ctrl & CTRL_BIG) ? e->sram_enabled : 1;
			if (slot >= 4 && sram) {
				ptr = NULL;
			} else if (type == TYPE_SSF) {
				ptr = e->flash + (e->ssf_banks[slot] & (FLASH_SIZE / SLOT_SIZE - 1)) * SLOT_SIZE;
			} else {
				ptr = e->flash + slot * SLOT_SIZE;
			}
		} else if (!slot) {
			ptr = e->boot_rom;
		} else if (slot == 4 || slot == 5) {
			ptr = e->flash + (e->regs[REG_BANK] & 7) * 2 * SLOT_SIZE + (slot - 4) * SLOT_SIZE;
		}
		if (m68k->mem_pointers[slot] != (uint16_t *)ptr) {
			m68k->mem_pointers[slot] = (uint16_t *)ptr;
			m68k_invalidate_code_range(m68k, slot * SLOT_SIZE, (slot + 1) * SLOT_SIZE);
		}
	}
	//the 68K side Z80 bank register path adds the bank to this base
	gen->z80->mem_pointers[2] = (uint8_t *)e->flash;
	gen_update_z80_bank_pointer(gen);
}

/*
 A game loaded straight into blastem gets the controllers its ROM DB entry asks for (Golden
 Axe II, for one, only works with a 3 button pad). Under EDMD the cart is the boot ROM, so
 look the game up from flash when the OS starts it, and go back to the configured devices
 for the menu.
*/
static void setup_game_io(genesis_context *gen, uint8_t game)
{
	edmd_state *e = gen->edmd;
	rom_info *info = &gen->header.info;
	info->port1_override = info->port2_override = info->ext_override = NULL;
	uint8_t type = e->regs[REG_CTRL] & CTRL_TYPE_MASK;
	if (game && (type == TYPE_GENESIS || type == TYPE_SSF)) {
		//the header's ROM end address gives the size the ROM DB hashes; flash is in host word order
		uint16_t *words = (uint16_t *)e->flash;
		uint32_t size = ((uint32_t)words[0x1A4 >> 1] << 16 | words[0x1A6 >> 1]) + 1;
		if (size < 0x200 || size > FLASH_SIZE) {
			size = FLASH_SIZE;
		}
		uint32_t alloc = nearest_pow2(size);
		uint16_t *rom = malloc(alloc);
		for (uint32_t i = 0; i < size >> 1; i++)
		{
			rom[i] = words[i];
		}
#ifndef BLASTEM_BIG_ENDIAN
		byteswap_rom(size, rom);
#endif
		tern_node *entry = romdb_find_entry(get_rom_db(), (uint8_t *)rom, size);
		free(rom);
		if (entry) {
			handle_io_overrides(entry, info);
		}
	}
	setup_io_devices(config, info, &gen->io);
	for (int i = 0; i < 3; i++)
	{
		io_port *port = gen->io.ports + i;
		if (port->device_type == IO_GAMEPAD6) {
			//a 3 button pad has no TH counter, don't start a 6 button one part way through
			port->device.pad.th_counter = 0;
			port->device.pad.timeout_cycle = 0;
		}
	}
	e->io_game = game;
}

/*
 update_map only drops translated code for slots whose pointer changed, and flash writes
 don't drop any. Slots 4 and 5 can point at the same part of flash in both modes, so drop
 everything when switching between the OS and a game, as the flash may have a new game.
*/
static void invalidate_cart_code(genesis_context *gen)
{
	m68k_invalidate_code_range(gen->m68k, 0, NUM_SLOTS * SLOT_SIZE);
}

static void enter_game_mode(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	uint8_t type = e->regs[REG_CTRL] & CTRL_TYPE_MASK;
	if (type == TYPE_SMS) {
		warning("EDMD: the OS started an SMS game, but SMS mode is not emulated\n");
	} else if (type == TYPE_CD_BIOS) {
		warning("EDMD: the OS started a Sega CD BIOS, but this is not emulated\n");
	}
	e->game_mode = 1;
	e->sram_enabled = 0;
	update_map(gen);
	invalidate_cart_code(gen);
	setup_game_io(gen, 1);
}

static void enter_boot_mode(genesis_context *gen);

static void reg_write(genesis_context *gen, uint32_t offset, uint16_t value)
{
	edmd_state *e = gen->edmd;
	switch (offset)
	{
	case 0:
		e->index = value;
		break;
	case 2: {
		uint8_t reg = e->index & 7;
		switch (reg)
		{
		case REG_SPI:
			spi_write(e, value);
			break;
		case REG_BANK:
			e->regs[reg] = value;
			update_map(gen);
			break;
		case REG_CTRL:
			e->regs[reg] = value;
			if (value & CTRL_GAME) {
				enter_game_mode(gen);
			}
			break;
		default:
			e->regs[reg] = value;
			break;
		}
		break;
	}
	case 4:
		e->sysctl = value;
		break;
	}
}

static uint16_t reg_read(genesis_context *gen, uint32_t offset)
{
	edmd_state *e = gen->edmd;
	switch (offset)
	{
	case 0:
		return e->index;
	case 2: {
		uint8_t reg = e->index & 7;
		switch (reg)
		{
		case REG_SPI:
			return spi_read(e);
		case REG_CPLD:
			return CPLD_VERSION;
		default:
			return e->regs[reg];
		}
	}
	case 4:
		return e->sysctl;
	case 6:
		return 0; //never busy
	}
	return 0xFFFF;
}

static void flash_write(edmd_state *e, uint32_t address, uint16_t value)
{
	uint32_t window = address & 0xFFFFF;
	uint32_t offset = (e->regs[REG_BANK] & 7) * 0x100000 + (window & ~1);
	if (e->prog_pending) {
		e->prog_pending--;
		//host word order, like the other ROM buffers
		((uint16_t *)e->flash)[offset >> 1] = value;
		e->flash_dirty = 1;
	} else if (window == 0xAAA && value == 0x2400) {
		//program: the next two words
		e->prog_pending = 2;
		e->erase_armed = 0;
	} else if (window == 0xAAA && value == 0x0008) {
		//erase setup, the sectors follow
		e->erase_armed = 1;
	} else if (value == 0x3000 && e->erase_armed) {
		memset(e->flash + (offset & ~(FLASH_SECTOR - 1)), 0xFF, FLASH_SECTOR);
		e->flash_dirty = 1;
	}
}

//cart RAM is on the low byte lane only
static uint16_t cart_ram_read(edmd_state *e, uint32_t index, uint16_t high)
{
	return high | e->cart_ram[index & (CART_RAM_SIZE - 1)];
}

//address is the full cart address here; the slot wrappers below add the slot base back
static uint16_t cart_read_w(uint32_t address, void *context)
{
	edmd_state *e = get_edmd(context);
	m68k_context *m68k = context;
	address &= 0x3FFFFE;
	if (e->game_mode) {
		//only called for unmapped slots, i.e. save RAM
		return cart_ram_read(e, (address & 0xFFFF) >> 1, 0xFF00);
	}
	if (address >= 0x80000 && address < 0x80010) {
		return reg_read(m68k->system, address & 0xF);
	}
	if (address >= 0x100000 && address < 0x140000) {
		return cart_ram_read(e, (address & 0x3FFFF) >> 1, 0);
	}
	return 0xFFFF;
}

static uint8_t cart_read_b(uint32_t address, void *context)
{
	uint16_t value = cart_read_w(address, context);
	return address & 1 ? value : value >> 8;
}

static uint8_t is_cart_ram(edmd_state *e, m68k_context *m68k, uint32_t address)
{
	address &= 0x3FFFFF;
	if (e->game_mode) {
		return address >= 0x200000 && !m68k->mem_pointers[address / SLOT_SIZE];
	}
	return address >= 0x100000 && address < 0x140000;
}

static void cart_write_w(uint32_t address, void *context, uint16_t value)
{
	edmd_state *e = get_edmd(context);
	m68k_context *m68k = context;
	address &= 0x3FFFFE;
	if (is_cart_ram(e, m68k, address)) {
		//the RAM is on the low byte lane
		uint32_t index = e->game_mode ? (address & 0xFFFF) >> 1 : (address & 0x3FFFF) >> 1;
		e->cart_ram[index] = value;
	} else if (e->game_mode) {
		//flash is read only while a game runs
	} else if (address >= 0x80000 && address < 0x80010) {
		reg_write(m68k->system, address & 0xF, value);
	} else if (address >= 0x200000 && address < 0x300000) {
		flash_write(e, address, value);
	}
}

static void cart_write_b(uint32_t address, void *context, uint8_t value)
{
	edmd_state *e = get_edmd(context);
	if (is_cart_ram(e, context, address)) {
		//only the odd byte lane has RAM
		if (address & 1) {
			cart_write_w(address, context, value);
		}
	} else {
		//byte writes put the byte on both halves of the bus
		cart_write_w(address, context, value << 8 | value);
	}
}

//memory map functions get the offset within their chunk, one set per 512 KB slot
#define SLOT_FUNCS(n) \
static uint16_t slot##n##_read_w(uint32_t address, void *context) { return cart_read_w(address | n * SLOT_SIZE, context); } \
static uint8_t slot##n##_read_b(uint32_t address, void *context) { return cart_read_b(address | n * SLOT_SIZE, context); } \
static void *slot##n##_write_w(uint32_t address, void *context, uint16_t value) { cart_write_w(address | n * SLOT_SIZE, context, value); return context; } \
static void *slot##n##_write_b(uint32_t address, void *context, uint8_t value) { cart_write_b(address | n * SLOT_SIZE, context, value); return context; }
SLOT_FUNCS(0)
SLOT_FUNCS(1)
SLOT_FUNCS(2)
SLOT_FUNCS(3)
SLOT_FUNCS(4)
SLOT_FUNCS(5)
SLOT_FUNCS(6)
SLOT_FUNCS(7)
static const read_16_fun slot_read_w[NUM_SLOTS] = {slot0_read_w, slot1_read_w, slot2_read_w, slot3_read_w, slot4_read_w, slot5_read_w, slot6_read_w, slot7_read_w};
static const read_8_fun slot_read_b[NUM_SLOTS] = {slot0_read_b, slot1_read_b, slot2_read_b, slot3_read_b, slot4_read_b, slot5_read_b, slot6_read_b, slot7_read_b};
static const write_16_fun slot_write_w[NUM_SLOTS] = {slot0_write_w, slot1_write_w, slot2_write_w, slot3_write_w, slot4_write_w, slot5_write_w, slot6_write_w, slot7_write_w};
static const write_8_fun slot_write_b[NUM_SLOTS] = {slot0_write_b, slot1_write_b, slot2_write_b, slot3_write_b, slot4_write_b, slot5_write_b, slot6_write_b, slot7_write_b};

static uint16_t edmd_mapper_read_w(uint32_t address, void *context)
{
	return 0xFFFF;
}

static uint8_t edmd_mapper_read_b(uint32_t address, void *context)
{
	return 0xFF;
}

//0xA130xx: the OS writes the bank registers as 0xA13000 + 2 * n, so only A1-A3 are decoded
static void mapper_write(genesis_context *gen, uint32_t address, uint8_t value)
{
	edmd_state *e = gen->edmd;
	uint8_t reg = (address & 0xE) >> 1;
	if (!reg) {
		//0xA130F1 (a word write to 0xA130F0 drives it too): save RAM switch for ROMs
		//that are bigger than 2 MB
		e->sram_enabled = value & 1;
	} else {
		e->ssf_banks[reg] = value;
	}
	if (e->game_mode) {
		update_map(gen);
	}
}

static void *edmd_mapper_write_w(uint32_t address, void *context, uint16_t value)
{
	m68k_context *m68k = context;
	mapper_write(m68k->system, address, value);
	return context;
}

static void *edmd_mapper_write_b(uint32_t address, void *context, uint8_t value)
{
	m68k_context *m68k = context;
	if (address & 1) {
		mapper_write(m68k->system, address, value);
	}
	return context;
}

rom_info edmd_configure_rom(uint8_t *rom, uint32_t rom_size, memmap_chunk const *base_map, uint32_t base_chunks)
{
	rom_info info;
	memset(&info, 0, sizeof(info));
	info.name = strdup("Mega EverDrive");
	info.rom = rom;
	info.rom_size = rom_size;
	info.mapper_type = MAPPER_EDMD;
	info.regions = REGION_J | REGION_U | REGION_E;
	//cart RAM: odd bytes, saved by the usual save RAM code
	info.save_type = RAM_FLAG_ODD;
	info.save_size = CART_RAM_SIZE;
	info.save_mask = CART_RAM_SIZE * 2 - 1;
	info.save_buffer = calloc(CART_RAM_SIZE, 1);
	info.map_chunks = NUM_SLOTS + 1 + base_chunks;
	info.map = calloc(info.map_chunks, sizeof(memmap_chunk));
	for (int slot = 0; slot < NUM_SLOTS; slot++)
	{
		memmap_chunk *chunk = info.map + slot;
		chunk->start = slot * SLOT_SIZE;
		chunk->end = (slot + 1) * SLOT_SIZE;
		chunk->mask = SLOT_SIZE - 1;
		chunk->ptr_index = slot;
		//the read functions are only called when the slot's pointer is NULL, writes always go to them
		chunk->flags = MMAP_READ | MMAP_PTR_IDX | MMAP_CODE | MMAP_FUNC_NULL;
		chunk->buffer = slot ? NULL : rom;
		chunk->read_16 = slot_read_w[slot];
		chunk->read_8 = slot_read_b[slot];
		chunk->write_16 = slot_write_w[slot];
		chunk->write_8 = slot_write_b[slot];
	}
	memmap_chunk *mapper = info.map + NUM_SLOTS;
	mapper->start = 0xA13000;
	mapper->end = 0xA13100;
	mapper->mask = 0xFF;
	mapper->read_16 = edmd_mapper_read_w;
	mapper->read_8 = edmd_mapper_read_b;
	mapper->write_16 = edmd_mapper_write_w;
	mapper->write_8 = edmd_mapper_write_b;
	memcpy(info.map + NUM_SLOTS + 1, base_map, sizeof(memmap_chunk) * base_chunks);
	return info;
}

/* ---- boot loader: finds /EDMD/MDOS.BIN the way the OS mounts the card ---- */

typedef struct {
	uint32_t fat_start;
	uint32_t root;          //FAT16: first root directory sector, FAT32: root cluster
	uint32_t root_sectors;  //FAT16 only
	uint32_t data_start;
	uint32_t clusters;
	uint8_t  sectors_per_cluster;
	uint8_t  is_fat32;
} fat_volume;

static uint8_t fat_type(const uint8_t *sector)
{
	if (!strncasecmp((const char *)sector + 0x36, "FAT16", 5)) {
		return 16;
	}
	if (!strncasecmp((const char *)sector + 0x52, "FAT32", 5)) {
		return 32;
	}
	return 0;
}

static uint8_t fat_mount(edmd_state *e, fat_volume *vol)
{
	uint8_t sector[SECTOR_SIZE];
	uint32_t start = 0;
	if (!sd_read_sector(e, 0, sector)) {
		return 0;
	}
	uint8_t type = fat_type(sector);
	if (!type) {
		//MBR: first partition
		start = le32(sector + 0x1C6);
		if (!sd_read_sector(e, start, sector)) {
			return 0;
		}
		type = fat_type(sector);
		if (!type) {
			return 0;
		}
	}
	if (le16(sector + 0xB) != SECTOR_SIZE || !sector[0xD] || !sector[0x10]) {
		return 0;
	}
	vol->is_fat32 = type == 32;
	vol->sectors_per_cluster = sector[0xD];
	uint32_t fat_size = vol->is_fat32 ? le32(sector + 0x24) : le16(sector + 0x16);
	uint32_t total = le16(sector + 0x13);
	if (!total) {
		total = le32(sector + 0x20);
	}
	vol->fat_start = start + le16(sector + 0xE);
	vol->root_sectors = (le16(sector + 0x11) * 32 + SECTOR_SIZE - 1) / SECTOR_SIZE;
	uint32_t root_start = vol->fat_start + sector[0x10] * fat_size;
	vol->data_start = root_start + vol->root_sectors;
	vol->root = vol->is_fat32 ? le32(sector + 0x2C) : root_start;
	vol->clusters = (total - (vol->data_start - start)) / vol->sectors_per_cluster + 2;
	return 1;
}

static uint32_t fat_next_cluster(edmd_state *e, fat_volume *vol, uint32_t cluster)
{
	uint8_t sector[SECTOR_SIZE];
	uint32_t offset = cluster * (vol->is_fat32 ? 4 : 2);
	if (!sd_read_sector(e, vol->fat_start + offset / SECTOR_SIZE, sector)) {
		return 0;
	}
	offset %= SECTOR_SIZE;
	return vol->is_fat32 ? le32(sector + offset) & 0x0FFFFFFF : le16(sector + offset);
}

static uint8_t fat_valid_cluster(fat_volume *vol, uint32_t cluster)
{
	return cluster >= 2 && cluster < vol->clusters;
}

static uint32_t cluster_sector(fat_volume *vol, uint32_t cluster)
{
	return vol->data_start + (cluster - 2) * vol->sectors_per_cluster;
}

//Looks for an 8.3 name ("NAME    EXT") in a directory; dir_cluster 0 is the FAT16 root
static uint8_t fat_find(edmd_state *e, fat_volume *vol, uint32_t dir_cluster, const char *name, uint8_t want_dir, uint32_t *cluster, uint32_t *size)
{
	uint8_t sector[SECTOR_SIZE];
	uint32_t sector_num = 0, left = 0;
	uint32_t limit = vol->clusters;
	if (!dir_cluster) {
		sector_num = vol->root;
		left = vol->root_sectors;
	}
	for (;;)
	{
		if (!left) {
			if (!dir_cluster || !fat_valid_cluster(vol, dir_cluster) || !limit--) {
				return 0;
			}
			sector_num = cluster_sector(vol, dir_cluster);
			left = vol->sectors_per_cluster;
			dir_cluster = fat_next_cluster(e, vol, dir_cluster);
		}
		if (!sd_read_sector(e, sector_num++, sector)) {
			return 0;
		}
		left--;
		for (const uint8_t *entry = sector; entry < sector + SECTOR_SIZE; entry += 32)
		{
			if (!entry[0]) {
				return 0;
			}
			uint8_t attr = entry[0xB];
			if (entry[0] == 0xE5 || attr == 0xF || (attr & 0x8) || !(attr & 0x10) != !want_dir) {
				continue;
			}
			uint8_t match = 1;
			for (int i = 0; i < 11 && match; i++)
			{
				match = toupper(entry[i]) == name[i];
			}
			if (match) {
				*cluster = (vol->is_fat32 ? (uint32_t)le16(entry + 0x14) << 16 : 0) | le16(entry + 0x1A);
				*size = le32(entry + 0x1C);
				return 1;
			}
		}
	}
}

static uint8_t load_os(edmd_state *e, uint8_t *dst, uint32_t *loaded)
{
	fat_volume vol;
	if (!fat_mount(e, &vol)) {
		return BOOT_NO_FAT;
	}
	uint32_t cluster, size;
	if (!fat_find(e, &vol, vol.is_fat32 ? vol.root : 0, "EDMD       ", 1, &cluster, &size)) {
		return BOOT_NO_OS;
	}
	if (!fat_find(e, &vol, cluster, "MDOS    BIN", 0, &cluster, &size) || !size) {
		return BOOT_NO_OS;
	}
	if (size > BOOT_OS_MAX) {
		size = BOOT_OS_MAX;
	}
	uint32_t copied = 0;
	while (copied < size)
	{
		if (!fat_valid_cluster(&vol, cluster)) {
			return BOOT_IO_ERROR;
		}
		uint32_t sector = cluster_sector(&vol, cluster);
		for (uint32_t i = 0; i < vol.sectors_per_cluster && copied < size; i++, copied += SECTOR_SIZE)
		{
			uint8_t buffer[SECTOR_SIZE];
			if (!sd_read_sector(e, sector + i, buffer)) {
				return BOOT_IO_ERROR;
			}
			uint32_t len = size - copied < SECTOR_SIZE ? size - copied : SECTOR_SIZE;
			memcpy(dst + copied, buffer, len);
		}
		if (copied < size) {
			cluster = fat_next_cluster(e, &vol, cluster);
		}
	}
	*loaded = size;
	return BOOT_OK;
}

//The OS given on the command line instead of the one on the card
static uint8_t load_os_file(edmd_state *e, uint8_t *dst, uint32_t *loaded)
{
	FILE *f = fopen(e->os_path, "rb");
	if (!f) {
		return BOOT_NO_OS_FILE;
	}
	size_t size = fread(dst, 1, BOOT_OS_MAX, f);
	fclose(f);
	if (!size) {
		return BOOT_NO_OS_FILE;
	}
	*loaded = size;
	return BOOT_OK;
}

//What the real boot loader does over SPI: mount the card and load MDOS.BIN. It is put
//in the boot ROM, and the loader stub copies it to work RAM.
static void stage_os(edmd_state *e)
{
	uint8_t *os = e->boot_rom + BOOT_OS;
	uint32_t size = 0;
	uint16_t status;
	if (!e->sd) {
		status = BOOT_NO_CARD;
	} else if (e->os_path) {
		status = load_os_file(e, os, &size);
	} else {
		status = load_os(e, os, &size);
	}
	if (status == BOOT_OK) {
		memset(os + size, 0, BOOT_OS_MAX - size);
#ifndef BLASTEM_BIG_ENDIAN
		byteswap_rom(BOOT_OS_MAX, (uint16_t *)os);
#endif
		debug_message("EDMD: loaded the OS (%u bytes) from %s\n", size, e->os_path ? e->os_path : "/EDMD/MDOS.BIN");
	} else if (status == BOOT_NO_OS_FILE) {
		warning("EDMD: cannot boot: the OS file %s could not be read\n", e->os_path);
	} else {
		static const char *const messages[] = {
			[BOOT_NO_CARD] = "the SD card image could not be opened",
			[BOOT_NO_FAT] = "no FAT16 or FAT32 file system was found on it",
			[BOOT_NO_OS] = "/EDMD/MDOS.BIN was not found on it",
			[BOOT_IO_ERROR] = "/EDMD/MDOS.BIN could not be read from it",
		};
		warning("EDMD: cannot boot from SD card image %s: %s\n", e->sd_path, messages[status]);
	}
	//the boot ROM is in host word order now
	((uint16_t *)e->boot_rom)[BOOT_STATUS >> 1] = status;
}

static void enter_boot_mode(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	e->game_mode = 0;
	e->sram_enabled = 0;
	memset(e->regs, 0, sizeof(e->regs));
	e->regs[REG_SD] = SD_CS_HIGH;
	e->index = 0;
	e->prog_pending = e->erase_armed = 0;
	//the boot loader initializes the card again, which ends whatever it was doing
	memset(&e->card, 0, sizeof(e->card));
	e->card.state = SD_IDLE;
	for (int i = 0; i < NUM_SLOTS; i++)
	{
		e->ssf_banks[i] = i;
	}
	stage_os(e);
	update_map(gen);
	invalidate_cart_code(gen);
	if (e->io_game) {
		setup_game_io(gen, 0);
	}
}

void edmd_init(genesis_context *gen)
{
	edmd_state *e = calloc(1, sizeof(edmd_state));
	gen->edmd = e;
	e->sd_path = pending_sd_path;
	e->os_path = pending_os_path;
	pending_sd_path = pending_os_path = NULL;
	e->boot_rom = (uint8_t *)gen->cart;
	e->cart_ram = gen->save_storage;
	e->flash = malloc(FLASH_SIZE);
	memset(e->flash, 0xFF, FLASH_SIZE);
	e->sd = fopen(e->sd_path, "r+b");
	if (!e->sd) {
		e->sd = fopen(e->sd_path, "rb");
		if (e->sd) {
			e->sd_read_only = 1;
			warning("EDMD: SD card image %s is read only, writes to the card are discarded\n", e->sd_path);
		}
	}
	if (e->sd) {
#ifdef _WIN32
		_fseeki64(e->sd, 0, SEEK_END);
		e->sd_size = _ftelli64(e->sd);
#else
		fseeko(e->sd, 0, SEEK_END);
		e->sd_size = ftello(e->sd);
#endif
	}
	//the boot loader leaves the card initialized and selected
	enter_boot_mode(gen);
}

void edmd_reset(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	if (!e->game_mode || (e->regs[REG_CTRL] & CTRL_MENU_ON_RESET)) {
		enter_boot_mode(gen);
	}
}

void edmd_free(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	if (!e) {
		return;
	}
	if (e->sd) {
		fclose(e->sd);
	}
	free(e->sd_path);
	free(e->os_path);
	free(e->flash);
	free(e);
	gen->edmd = NULL;
}

uint8_t edmd_version_reg(genesis_context *gen, uint8_t value)
{
	edmd_state *e = gen->edmd;
	//MegaKey: the region bits come from register 6
	if (e->regs[REG_CTRL] & CTRL_REGION) {
		value = (value & 0x3F) | (e->regs[REG_REGION] & 0xC0);
	}
	return value;
}

static char *flash_path(genesis_context *gen)
{
	return path_append(gen->header.save_dir, "edmd_flash.bin");
}

void edmd_load_flash(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	char *path = flash_path(gen);
	FILE *f = fopen(path, "rb");
	if (f) {
		size_t read = fread(e->flash, 1, FLASH_SIZE, f);
		fclose(f);
#ifndef BLASTEM_BIG_ENDIAN
		byteswap_rom(FLASH_SIZE, (uint16_t *)e->flash);
#endif
		debug_message("EDMD: loaded %u bytes of flash from %s\n", (uint32_t)read, path);
	}
	free(path);
}

void edmd_persist(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	if (!e->flash_dirty) {
		return;
	}
	char *path = flash_path(gen);
	FILE *f = fopen(path, "wb");
	if (f) {
		//big endian on disk, like a ROM dump
#ifndef BLASTEM_BIG_ENDIAN
		byteswap_rom(FLASH_SIZE, (uint16_t *)e->flash);
#endif
		fwrite(e->flash, 1, FLASH_SIZE, f);
#ifndef BLASTEM_BIG_ENDIAN
		byteswap_rom(FLASH_SIZE, (uint16_t *)e->flash);
#endif
		fclose(f);
		e->flash_dirty = 0;
		printf("Saved EDMD flash to %s\n", path);
	} else {
		warning("EDMD: failed to write flash to %s\n", path);
	}
	free(path);
}

//Flash and the SD card are storage and stay as they are. Cart RAM goes in, because the
//OS keeps its state there (settings, what is loaded, its heap) besides the game's save.
void edmd_serialize(genesis_context *gen, serialize_buffer *buf)
{
	edmd_state *e = gen->edmd;
	sd_card *card = &e->card;
	for (int i = 0; i < NUM_REGS; i++)
	{
		save_int16(buf, e->regs[i]);
	}
	save_int16(buf, e->index);
	save_int16(buf, e->sysctl);
	save_int16(buf, e->latch);
	save_buffer8(buf, e->ssf_banks, sizeof(e->ssf_banks));
	save_int8(buf, e->game_mode);
	save_int8(buf, e->sram_enabled);
	save_int8(buf, e->prog_pending);
	save_int8(buf, e->erase_armed);
	save_int32(buf, card->lba);
	save_int16(buf, card->pos);
	save_buffer8(buf, card->cmd, sizeof(card->cmd));
	save_int8(buf, card->cmd_len);
	save_buffer8(buf, card->resp, sizeof(card->resp));
	save_int8(buf, card->resp_len);
	save_int8(buf, card->resp_pos);
	save_int8(buf, card->state);
	save_int8(buf, card->after_busy);
	save_int8(buf, card->busy);
	save_int8(buf, card->multi);
	save_int8(buf, card->app_cmd);
	save_int8(buf, card->idle);
	save_buffer8(buf, card->block, sizeof(card->block));
	save_buffer8(buf, e->cart_ram, CART_RAM_SIZE);
}

void edmd_deserialize(deserialize_buffer *buf, genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	sd_card *card = &e->card;
	for (int i = 0; i < NUM_REGS; i++)
	{
		e->regs[i] = load_int16(buf);
	}
	e->index = load_int16(buf);
	e->sysctl = load_int16(buf);
	e->latch = load_int16(buf);
	load_buffer8(buf, e->ssf_banks, sizeof(e->ssf_banks));
	e->game_mode = load_int8(buf);
	e->sram_enabled = load_int8(buf);
	e->prog_pending = load_int8(buf);
	e->erase_armed = load_int8(buf);
	card->lba = load_int32(buf);
	card->pos = load_int16(buf);
	load_buffer8(buf, card->cmd, sizeof(card->cmd));
	card->cmd_len = load_int8(buf);
	load_buffer8(buf, card->resp, sizeof(card->resp));
	card->resp_len = load_int8(buf);
	card->resp_pos = load_int8(buf);
	card->state = load_int8(buf);
	card->after_busy = load_int8(buf);
	card->busy = load_int8(buf);
	card->multi = load_int8(buf);
	card->app_cmd = load_int8(buf);
	card->idle = load_int8(buf);
	load_buffer8(buf, card->block, sizeof(card->block));
	load_buffer8(buf, e->cart_ram, CART_RAM_SIZE);
	if (card->cmd_len >= sizeof(card->cmd) || card->resp_len > sizeof(card->resp) || card->pos >= sizeof(card->block)) {
		card->cmd_len = card->resp_len = card->resp_pos = card->pos = 0;
		card->state = SD_IDLE;
	}
	update_map(gen);
	if (e->io_game != e->game_mode) {
		setup_game_io(gen, e->game_mode);
	}
}
