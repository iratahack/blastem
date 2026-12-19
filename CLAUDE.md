# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

This is the libretro fork of BlastEm (`origin` is `libretro/blastem`, and the default branch is `libretro`). BlastEm is a Sega Genesis/Mega Drive emulator written in C (gnu99). It also covers Sega CD, 32X, SMS/GG/SG-1000, Pico/Copera, ColecoVision, LaserActive and Jaguar (partial), plus a VGM/media player. This fork exists mostly to build BlastEm as a libretro core. Most recent work is in `libblastem.c` and the libretro build files, and commit subjects are usually prefixed `libretro: ...`.

## Building

There are two entry points:

- **libretro core** (the main target here): `make -f Makefile.libretro`. It works out the platform and ABI, then calls the main `Makefile` with the target `libblastem.so`/`.dll`/`.dylib` (`libblastem.a` for emscripten). It copies the result to `blastem_libretro.<ext>`. Select a target with `platform=` (`emscripten`, `android-arm64`, `ios-arm64`, `tvos-arm64`, ...). Cross builds detect the CPU from `$(CC) -dumpmachine`.
- **Standalone SDL emulator and tools**: `make` (the default `all` builds `blastem`, `dis`, `zdis`, `upddis`, `sh2dis` and `termhelper`). It needs SDL2 (`SDL=sdl3` is optional), GL/GLEW, and GTK if available for the file chooser.

Useful Makefile variables: `DEBUG=1` (objects in `obj/debug`, `-O0 -g3`), `NOLTO=1`, `CPU=<arch>`, `NEW_CORE=1`, `NEW_Z80=1`, `PYTHON=<interpreter>`, `NOGL`, `USE_GLES`, `HOST_ZLIB`.

Build details:
- Objects go in `obj/release` or `obj/debug`. Library objects go in a separate `$(OBJDIR)/lib` subdirectory, because they're compiled with `-fPIC -DIS_LIB -DDISABLE_NUKLEAR`. `make clean` removes all of it.
- **Python 3 is a hard build requirement.** `cpu_dsl.py` turns `*.cpu` CPU descriptions (`m68k.cpu`, `z80.cpu`, `sh2.cpu`, `upd78k2.cpu`, `svp.cpu`) into `.c`/`.h` files at build time. The SH2 and uPD78K2 cores are always generated. Files like `sh2.c`, `upd78k2.c` and `m68k.c` are build outputs: edit the `.cpu` file, never the generated C.
- `rom.db` and `systems.cfg` are embedded as C strings (`rom.db.c`, `systems.cfg.c`) through sed rules, because the libretro core has no data files beside it.
- The libretro shared library exports only the libretro API, through `link.T` and `-Bsymbolic` on ELF targets. Keep that in place: frontends that load another library with clashing symbols have crashed without it.

## CPU core selection (important)

- On x86_64/i686, the default is the **JIT** cores: `m68k_core.c` + `m68k_core_x86.c` and `z80_to_x86.c`, built on `gen_x86.c`/`backend_x86.c`.
- Every other architecture (aarch64, arm, mips, riscv, wasm, Android, iOS/tvOS) forces `NEW_CORE=1`. That selects the **generated interpreter** cores from `m68k.cpu`/`z80.cpu` and defines `-DNEW_CORE`/`-DNEW_Z80`.
- So a change to CPU behaviour or timing can need fixing in both implementations. Code that touches the CPU context often branches on `#ifdef NEW_CORE`. Use `NEW_Z80=1` on its own to pair the JIT 68K with the generated Z80 when you need to bisect a timing difference.

## Testing

There is no unit test suite or CI test stage. CI (`.gitlab-ci.yml`) only builds the core for each libretro platform, using `Makefile.libretro`. The CPU cores can be checked against a reference build:
- 68K: `gentests.py` writes test programs into `generated_tests/`, `maketests.py` assembles them with `vasmm68k_mot`, and `comparetests.py` runs `./trans` against `../blastem_clean/trans` (build `trans` with `make trans`).
- Z80: `ztestgen`/`ztestrun`, compared by `zcompare.py` against `../blastem_clean/ztestrun`.
- In practice, check changes by building the core and loading ROMs in a libretro frontend such as RetroArch, or with the standalone `./blastem rom.bin` (`-h` lists the options).

## Architecture

- **System abstraction** (`system.h`/`system.c`): each emulated machine (`genesis.c`, `segacd.c`, `32x.c`, `sms.c`, `coleco.c`, `jaguar.c`, `mediaplayer.c`, `laseractive.c`, ...) embeds a `system_header` as its first member. That header is a vtable of function pointers (`start_context`, `resume_context`, `serialize`/`deserialize`, `gamepad_down`, `load_save`/`persist_save`, ...). `detect_system_type()` and `alloc_config_system()` pick and build the machine from the loaded `system_media`. Sega CD and 32X wrap a Genesis context.
- **Frontends**: `blastem.c` (the standalone main loop) with `render_sdl.c`, `bindings.c`, `menu.c`/`nuklear_ui` and `debug.c`/`gdb_remote.c`. For libretro, `libblastem.c` replaces all of these. It implements the `retro_*` API and the `render_*` functions the core calls (framebuffers, audio, overscan). It also handles core options (which mirror config keys from `default.cfg`), save RAM and Sega CD backup RAM in Genesis Plus GX's file layouts, disc control and m3u playlists, and file access through the frontend VFS (`vfs_file.c`). `lib_stubs.c` stubs out UI and debugger entry points the core calls but the library doesn't link. In core code, use `#ifdef IS_LIB` for behaviour specific to the library build.
- **Config**: `tern.c` is a ternary-tree key/value store used everywhere for config (`config.c`, `default.cfg`), machine definitions (`systems.cfg`) and the ROM database (`romdb.c` + `rom.db`, which handles mappers, save types and peripherals). Cartridge mappers live in their own files (`sega_mapper.c`, `realtec.c`, `xband.c`, `nor.c`, `i2c.c`, `jcart.c`, `multi_game.c`, ...).
- **Video and sound**: `vdp.c` is the Genesis/SMS VDP and the largest timing-critical file. It has a slot-at-a-time renderer and a line-at-a-time H40 path that must produce matching output. `ym2612.c`, `psg.c`, `rf5c164.c` (Sega CD PCM) and `pico_pcm.c` are the sound chips. `render_audio.c` resamples and mixes their output.
- **Sega CD**: `segacd.c` (sub-CPU, memory and gate array), `cdd_mcu.c` (drive), `lc8951.c` (CD controller), `cd_graphics.c`, `cdimage.c` (cue/bin/iso/toc) and `chdimage.c` (CHD via the bundled `libchdr`/`lzma`/`zlib`). Sectors are numbered from the lead-in.
- **Mega EverDrive (EDMD)**: `edmd.c` models the flash cart for `blastem -E sdcard.img -B BOOTROM.BIN` (`-M` boots a host MDOS.BIN). It runs a dump of the cart's real boot ROM, which is loaded at run time from the `-B` file and not shipped with BlastEm, which initializes the SD card over SPI, mounts its FAT filesystem and loads `/EDMD/MDOS.BIN` itself; `-M` patches the ROM's load call to copy the host file instead. The model switches the 8 cart slots between boot mode (boot ROM, registers at 0x80000, cart RAM, flash window) and game mode through `mem_pointers`. While a flash program or erase is in progress (timed from the write, `FLASH_PROG_US`/`FLASH_ERASE_US`), the busy flag at 0x80006 is set and every read of the flash chip, the boot ROM included, returns the chip's status word (DQ7 inverted data, DQ6 toggling), with a warning the first time the boot ROM is read; so program and erase loops must run from work RAM, as on the cart. When the OS starts a game, the game is looked up in `rom.db` from flash and its `device_overrides` are applied (some games, such as Golden Axe II, need a 3-button pad). The configured devices come back when the cart returns to the menu. The OS it runs is reverse-engineered in a separate repo (EDMD); its driver and `test/emutest.py` are the reference for the register model.
- **Save states**: `serialize.c` provides a sectioned binary format. Each component has its own serialize/deserialize pair, used by libretro save states and run-ahead. `gst.c` handles the legacy GST format.
