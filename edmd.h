#ifndef EDMD_H_
#define EDMD_H_
/*
 Mega EverDrive (EDMD) cartridge model.

 The cart boots into its own boot ROM, which loads the OS (/EDMD/MDOS.BIN on the SD
 card) into work RAM and runs it. The OS browses the SD card, writes the chosen game
 into the cart's flash and then switches the cart into game mode. See edmd.c for the
 hardware model.
*/
#include <stdint.h>
#include "system.h"
#include "romdb.h"
#include "serialize.h"

typedef struct genesis_context genesis_context;
typedef struct edmd_state edmd_state;

//Puts the boot ROM dump from boot_rom_path (up to 512 KB) in media and remembers
//sd_image_path for the cart that the boot ROM gets configured with. os_path, if not
//NULL, is booted instead of /EDMD/MDOS.BIN on the card. Returns NULL on success, or
//what went wrong.
const char *edmd_load_media(const char *sd_image_path, const char *boot_rom_path, const char *os_path, system_media *media);
uint8_t edmd_detect(uint8_t *rom, uint32_t rom_size);
rom_info edmd_configure_rom(uint8_t *rom, uint32_t rom_size, memmap_chunk const *base_map, uint32_t base_chunks);
//Called once the 68K context exists (power on)
void edmd_init(genesis_context *gen);
//Called on a soft reset, before the 68K reads its vectors
void edmd_reset(genesis_context *gen);
void edmd_free(genesis_context *gen);
//Called when the 68K cycle count is rebased
void edmd_adjust_cycles(genesis_context *gen, uint32_t deduction);
uint8_t edmd_version_reg(genesis_context *gen, uint8_t value);
void edmd_load_flash(genesis_context *gen);
void edmd_persist(genesis_context *gen);
void edmd_serialize(genesis_context *gen, serialize_buffer *buf);
void edmd_deserialize(deserialize_buffer *buf, genesis_context *gen);

#endif //EDMD_H_
