/*
 Mega EverDrive (EDMD) cartridge model.

 Copyright 2026. This file is part of BlastEm.
 BlastEm is free software distributed under the terms of the GNU General Public License version 3 or greater. See COPYING for full license text.

 The register model follows the EDMD OS sources (the C port of MDOSV1.BIN: hybrid/boot.s,
 c/boot.c and its test harness test/emutest.py), and the cart's own boot ROM drives the
 same registers:

 Boot mode (power on, and reset when the game was started with "reset to menu"):
   000000-07FFFF  boot ROM: a dump of the real one ("EverDrive-MD bootloader v2"), read
                  from the file given with -B, blank above its end. It sets up the console, initializes the SD card over
                  SPI, mounts its FAT file system and loads /EDMD/MDOS.BIN to work RAM at
                  0xFF0000. The OS reads its font, boot info and USB callbacks through the
                  descriptor at 0x200, and the version words at 0x1A0-0x1A7.
   080000-08000F  register file: +0 index, +2 data of register [index], +4 system control,
                  +6 status: non-zero while the flash is programming or erasing
                    reg 0  SPI data: a write clocks 8 or 16 bits, a read returns the last
                           received bits (and clocks 0xFF/0xFFFF in auto-read mode)
                    reg 1  SD control: bit 0 chip select high, bit 2 16-bit transfers,
                           bit 3 auto-read. Bit 15 reads back bit 0 of the last 0xA130xx
                           write (the boot ROM's self test checks it)
                    reg 3  flash bank (1 MB) shown in the 0x200000 window
                    reg 4  control: bits 0-2 game type, bit 3 start game, bit 4 ROM above
                           2 MB, bit 5 region override (reg 6 on the version port),
                           bit 6 reset returns to the menu
                    reg 6  region override value, reg 7 CPLD version
   100000-13FFFF  cart RAM: 128 KB, 8-bit, on the odd addresses (the OS keeps its settings
                  at the top, and a game's save RAM is the first 32 KB)
   200000-2FFFFF  1 MB window into the 8 MB flash. Program: 0x2400 to 0x200AAA, then two
                  words. Erase: unlock sequence ending in 0x0008 at 0x200AAA, then 0x3000
                  to each 8 KB sector. While a program or erase is in progress the chip
                  answers every read with its status word (DQ7 inverted data, DQ6 toggling),
                  and the boot ROM is in the same chip: reading it then, which includes
                  running code from it, gets status words, not the code. So every routine
                  that programs or erases the flash has to run from work RAM and wait for
                  the busy flag at +6 before anything reads the boot ROM again.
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
#include "genesis.h"
#include "edmd.h"
#include "util.h"
#include "paths.h"
#include "blastem.h"
#include "romdb.h"
#include "io.h"

#define SLOT_SIZE      0x80000
#define NUM_SLOTS      8
#define BOOT_ROM_SIZE  SLOT_SIZE
//-M: the host OS is put in the blank part of the boot ROM, the loader copies it from there
#define BOOT_OS        0x10000
//the loader reads 0x70 sectors: work RAM up to its file system state at 0xFFE000
#define BOOT_OS_MAX    0xE000
#define FLASH_SIZE     (8 * 1024 * 1024)
#define FLASH_SECTOR   0x2000
#define CART_RAM_SIZE  0x20000
#define GAME_SRAM_SIZE 0x8000
#define SECTOR_SIZE    512
//flash busy times in microseconds: typical for this kind of part, not measured on a cart
#define FLASH_PROG_US  10
#define FLASH_ERASE_US 1000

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
#define SD_MAPPER_BIT 0x8000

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

enum {
	FLASH_READY,
	FLASH_PROGRAMMING,
	FLASH_ERASING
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
	uint8_t  flash_busy;     //FLASH_PROGRAMMING or FLASH_ERASING until busy_until
	uint8_t  status_toggle;  //DQ6, flips on every status read
	uint8_t  busy_warned;    //the boot ROM was read during this busy period
	uint8_t  rom_unmapped;   //slot 0 reads go through cart_read_w (after the first flash operation)
	uint8_t  rom_read;       //boot ROM read through cart_read_w since its code was last dropped
	uint16_t status_dq7;     //DQ7 of both bytes: inverted data while programming, 0 while erasing
	uint32_t busy_until;     //68K cycle (master clocks) the operation ends
	uint8_t  flash_dirty;
	uint8_t  sd_read_only;
	uint8_t  io_game;        //the IO ports are set up for the game in flash, not the OS
	sd_card  card;
};

static char *pending_sd_path;
static char *pending_os_path;

/*
 -M: the loader still mounts the card, but instead of opening /EDMD/MDOS.BIN and reading
 0x70 sectors of it to 0xFF0000 (0x4B90-0x4BBF: the open and read calls and their error
 checks), it copies the OS put at BOOT_OS (m68k-elf-as -m68000):
   lea 0x10000,a0; lea 0xFF0000,a1; move.w #BOOT_OS_MAX/4-1,d1
   1: move.l (a0)+,(a1)+; dbra d1,1b
   bra.s 0x4BC0          sets the SD card type in the OS header, calls the OS entry
*/
#define BOOT_LOAD 0x4B90
static const uint8_t boot_load_orig[] = {
	0x42, 0xA7, 0x48, 0x79, 0x00, 0x00, 0x58, 0x52, 0x4E, 0xB9, 0x00, 0x00, 0x40, 0xD8
};
static const uint8_t boot_load_host[] = {
	0x41, 0xF9, 0x00, 0x01, 0x00, 0x00, 0x43, 0xF9, 0x00, 0xFF, 0x00, 0x00, 0x32, 0x3C, 0x37, 0xFF,
	0x22, 0xD8, 0x51, 0xC9, 0xFF, 0xFC, 0x60, 0x18
};

//the vectors and header identify the boot ROM; the code past them differs with -M
#define BOOT_ID_SIZE 0x200
static uint8_t pending_boot_id[BOOT_ID_SIZE];

//Reads the boot ROM dump (big endian, like a ROM file) into a boot slot of blank flash
static const char *load_boot_rom(const char *path, uint8_t host_os, uint8_t **out)
{
	FILE *f = fopen(path, "rb");
	if (!f) {
		return "could not be opened";
	}
	uint8_t *rom = aligned_calloc(1, BOOT_ROM_SIZE, 16);
	memset(rom, 0xFF, BOOT_ROM_SIZE);
	size_t size = fread(rom, 1, BOOT_ROM_SIZE, f);
	uint8_t too_big = size == BOOT_ROM_SIZE && fgetc(f) != EOF;
	fclose(f);
	const char *err = NULL;
	if (too_big) {
		err = "is bigger than 512 KB";
	} else if (size < BOOT_ID_SIZE) {
		err = "is too small (under 512 bytes)";
	} else if (host_os && memcmp(rom + BOOT_LOAD, boot_load_orig, sizeof(boot_load_orig))) {
		//patched for -M below; that needs the v2 loader's code at BOOT_LOAD
		err = "does not have the OS load code of the EverDrive-MD bootloader v2 that -M needs";
	} else if (host_os) {
		//-M puts the OS at BOOT_OS, which is blank in the v2 dump
		for (uint32_t i = BOOT_OS; i < BOOT_OS + BOOT_OS_MAX && !err; i++)
		{
			if (rom[i] && rom[i] != 0xFF) {
				err = "has data at 0x10000-0x1DFFF, where -M puts the OS";
			}
		}
	}
	if (err) {
		aligned_free(rom);
		return err;
	}
	if (host_os) {
		memcpy(rom + BOOT_LOAD, boot_load_host, sizeof(boot_load_host));
	}
	*out = rom;
	return NULL;
}

const char *edmd_load_media(const char *sd_image_path, const char *boot_rom_path, const char *os_path, system_media *media)
{
	FILE *f = fopen(sd_image_path, "rb");
	if (!f) {
		return "the SD card image could not be opened";
	}
	fclose(f);
	uint8_t *rom;
	const char *err = load_boot_rom(boot_rom_path, os_path != NULL, &rom);
	if (err) {
		static char message[1024];
		snprintf(message, sizeof(message), "boot ROM %s %s", boot_rom_path, err);
		return message;
	}
	free(pending_sd_path);
	pending_sd_path = strdup(sd_image_path);
	free(pending_os_path);
	pending_os_path = os_path ? strdup(os_path) : NULL;
	memcpy(pending_boot_id, rom, BOOT_ID_SIZE);
	memset(media, 0, sizeof(*media));
	media->buffer = rom;
	media->size = BOOT_ROM_SIZE;
	media->type = MEDIA_CART;
	media->orig_path = strdup(sd_image_path);
	media->dir = path_dirname(sd_image_path);
	media->name = basename_no_extension(sd_image_path);
	media->extension = path_extension(sd_image_path);
	return NULL;
}

uint8_t edmd_detect(uint8_t *rom, uint32_t rom_size)
{
	return pending_sd_path && rom_size == BOOT_ROM_SIZE && !memcmp(rom, pending_boot_id, BOOT_ID_SIZE);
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
	if (!e->sd || (e->regs[REG_SD] & SD_CS_HIGH)) {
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

static uint8_t *window_ptr(edmd_state *e, int slot)
{
	return e->flash + (e->regs[REG_BANK] & 7) * 2 * SLOT_SIZE + (slot - 4) * SLOT_SIZE;
}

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
			ptr = e->rom_unmapped ? NULL : e->boot_rom;
		} else if ((slot == 4 || slot == 5) && !e->flash_busy) {
			ptr = window_ptr(e, slot);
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

static uint32_t us_to_mclks(genesis_context *gen, uint32_t us)
{
	return (uint64_t)gen->normal_clock * us / 1000000;
}

/*
 While the flash is busy, reads of the chip (the boot ROM in slot 0 and the window in slots 4
 and 5) go to cart_read_w, which gives status words. No code runs from the window, so its
 slots only swap their pointer. Code translated from the boot ROM has to be dropped when an
 operation starts, but doing that for every 4 bytes programmed would be slow: after the first
 operation of a boot, slot 0 stays unmapped (cart_read_w reads it, also for translation),
 so rom_read tells whether any boot ROM code was translated since it was last dropped.
 enter_boot_mode maps it again, the 68K reset reads its vectors through the pointer.
*/
static void map_window(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	for (int slot = 4; slot <= 5; slot++)
	{
		gen->m68k->mem_pointers[slot] = e->flash_busy ? NULL : (uint16_t *)window_ptr(e, slot);
	}
}

static void drop_boot_rom_code(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	if (!e->rom_unmapped) {
		e->rom_unmapped = 1;
		update_map(gen);
	} else if (e->rom_read) {
		m68k_invalidate_code_range(gen->m68k, 0, SLOT_SIZE);
	}
	e->rom_read = 0;
}

//Ends the program or erase once its time is up; returns whether the flash is still busy
static uint8_t flash_check_busy(genesis_context *gen)
{
	edmd_state *e = gen->edmd;
	if (e->flash_busy && gen->m68k->cycles >= e->busy_until) {
		e->flash_busy = FLASH_READY;
		map_window(gen);
		//code translated from status words
		drop_boot_rom_code(gen);
	}
	return e->flash_busy != FLASH_READY;
}

static void flash_start_busy(genesis_context *gen, uint8_t op, uint32_t us)
{
	edmd_state *e = gen->edmd;
	uint32_t now = gen->m68k->cycles;
	//sector erases queued while one runs go after it
	uint32_t start = e->flash_busy && e->busy_until > now ? e->busy_until : now;
	e->busy_until = start + us_to_mclks(gen, us);
	if (!e->flash_busy) {
		e->busy_warned = 0;
		drop_boot_rom_code(gen);
	}
	e->flash_busy = op;
	map_window(gen);
}

static uint16_t flash_status(genesis_context *gen, uint32_t address)
{
	edmd_state *e = gen->edmd;
	if (address < SLOT_SIZE && !e->busy_warned) {
		e->busy_warned = 1;
		warning("EDMD: the 68K read the boot ROM at %06X while the flash was %s. The boot ROM is in the flash chip, "
			"which answers with status words until it is done, so code running from the boot ROM then gets "
			"status words, not its code; flash program and erase routines must run from work RAM.\n",
			address, e->flash_busy == FLASH_ERASING ? "erasing" : "programming");
	}
	e->status_toggle ^= 1;
	return e->status_dq7 | (e->status_toggle ? 0x4040 : 0);
}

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
		case REG_SD:
			return (e->regs[reg] & ~SD_MAPPER_BIT) | (e->sram_enabled ? SD_MAPPER_BIT : 0);
		case REG_CPLD:
			return CPLD_VERSION;
		default:
			return e->regs[reg];
		}
	}
	case 4:
		return e->sysctl;
	case 6:
		return flash_check_busy(gen);
	}
	return 0xFFFF;
}

static void flash_write(genesis_context *gen, uint32_t address, uint16_t value)
{
	edmd_state *e = gen->edmd;
	uint32_t window = address & 0xFFFFF;
	uint32_t offset = (e->regs[REG_BANK] & 7) * 0x100000 + (window & ~1);
	if (flash_check_busy(gen)) {
		//only more sector erases are taken while the chip is busy
		if (e->flash_busy == FLASH_ERASING && value == 0x3000 && e->erase_armed) {
			memset(e->flash + (offset & ~(FLASH_SECTOR - 1)), 0xFF, FLASH_SECTOR);
			e->flash_dirty = 1;
			flash_start_busy(gen, FLASH_ERASING, FLASH_ERASE_US);
		}
		return;
	}
	if (e->prog_pending) {
		e->prog_pending--;
		//host word order, like the other ROM buffers
		((uint16_t *)e->flash)[offset >> 1] = value;
		e->flash_dirty = 1;
		if (!e->prog_pending) {
			e->status_dq7 = ~value & 0x8080;
			flash_start_busy(gen, FLASH_PROGRAMMING, FLASH_PROG_US);
		}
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
		e->status_dq7 = 0;
		flash_start_busy(gen, FLASH_ERASING, FLASH_ERASE_US);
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
	if (address < SLOT_SIZE || (address >= 0x200000 && address < 0x300000)) {
		//the flash chip: the boot ROM once it is unmapped, the window while it is busy
		if (flash_check_busy(m68k->system)) {
			if (address < SLOT_SIZE) {
				e->rom_read = 1;
			}
			return flash_status(m68k->system, address);
		}
		if (address < SLOT_SIZE) {
			e->rom_read = 1;
			return ((uint16_t *)e->boot_rom)[address >> 1];
		}
		return ((uint16_t *)window_ptr(e, address / SLOT_SIZE))[(address & (SLOT_SIZE - 1)) >> 1];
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
		flash_write(m68k->system, address, value);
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

/* ---- boot mode ---- */

//-M: the OS from the host, in the boot ROM where the patched loader copies it from
static void stage_host_os(edmd_state *e)
{
	uint8_t *os = e->boot_rom + BOOT_OS;
	memset(os, 0, BOOT_OS_MAX);
	FILE *f = fopen(e->os_path, "rb");
	size_t size = 0;
	if (f) {
		size = fread(os, 1, BOOT_OS_MAX, f);
		//images are often padded, only warn when what doesn't fit isn't padding
		int c;
		while ((c = fgetc(f)) != EOF && (c == 0 || c == 0xFF)) {}
		if (c != EOF) {
			warning("EDMD: only the first %u bytes of the OS file %s fit in work RAM, like on the real cart\n", BOOT_OS_MAX, e->os_path);
		}
		fclose(f);
	}
	if (!size) {
		warning("EDMD: the OS file %s could not be read\n", e->os_path);
	} else {
		debug_message("EDMD: loaded the OS (%u bytes) from %s\n", (uint32_t)size, e->os_path);
	}
#ifndef BLASTEM_BIG_ENDIAN
	//the rest of the boot ROM is in host word order
	byteswap_rom(BOOT_OS_MAX, (uint16_t *)os);
#endif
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
	e->flash_busy = FLASH_READY;
	e->rom_unmapped = e->rom_read = 0;
	//the boot ROM starts the card over with CMD0, which ends whatever it was doing
	memset(&e->card, 0, sizeof(e->card));
	e->card.state = SD_IDLE;
	e->card.idle = 1;
	for (int i = 0; i < NUM_SLOTS; i++)
	{
		e->ssf_banks[i] = i;
	}
	if (e->os_path) {
		stage_host_os(e);
	}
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
	if (!e->sd) {
		warning("EDMD: SD card image %s could not be opened, the boot ROM will find no card\n", e->sd_path);
	}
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

void edmd_adjust_cycles(genesis_context *gen, uint32_t deduction)
{
	edmd_state *e = gen->edmd;
	e->busy_until = e->busy_until > deduction ? e->busy_until - deduction : 0;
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
	//the flash data is not in the state, so neither is an operation on it
	e->flash_busy = FLASH_READY;
	e->rom_read = 1;
	if (card->cmd_len >= sizeof(card->cmd) || card->resp_len > sizeof(card->resp) || card->pos >= sizeof(card->block)) {
		card->cmd_len = card->resp_len = card->resp_pos = card->pos = 0;
		card->state = SD_IDLE;
	}
	update_map(gen);
	if (e->io_game != e->game_mode) {
		setup_game_io(gen, e->game_mode);
	}
}
