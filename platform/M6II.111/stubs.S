/** \file
 * Entry points into the firmware image.
 *
 * These are the functions that we can call from our tasks
 * in the Canon 1.1.1 firmware for the EOS M6 Mark II
 *
 */
/*
 * Copyright (C) 2025 Magic Lantern Team
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the
 * Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor,
 * Boston, MA  02110-1301, USA.
 */


// A big chunk of this file was auto-generated from Ghidra project
// using R.180 as a stubs source

#include <stub.h>

/** Startup **/
THUMB_FN(0xe0040104, cstart)
THUMB_FN(0xe059a5f4, bzero32)
THUMB_FN(0xe028bcfc, create_init_task)
THUMB_FN(0xe0599200, dcache_clean)
THUMB_FN(0xe005e63c, dcache_clean_multicore)
THUMB_FN(0xe05992d4, icache_invalidate)
/* next to dcache_clean (DCCMVAC loop): the same loop with DCIMVAC
 * (c7, c6, 1) and DCCIMVAC (c7, c14, 1); (addr, size), 32-byte lines */
THUMB_FN(0xe0599198, dcache_invalidate_range)
THUMB_FN(0xe0599264, dcache_clean_invalidate_range)
THUMB_FN(0xe0040236, init_task)

// Not really startup, but used by MMU remap stuff during startup,
// if you do early MMU patching
THUMB_FN(0xe02be544, memcpy_dryos)
THUMB_FN(0xe0576e86, change_mmu_tables) // Updates TTBRs and does TLB maintenance.
                                        // To find a copy outside of bootloader, try search for hex bytes
                                        // of first instr;  mov.w   r3,#0x55555555

/** Tasks **/
DATA_PTR(0x1010, current_interrupt)
DATA_PTR(0x1028, current_task)
THUMB_FN(0xe058599a, msleep)
THUMB_FN(0xe059da7a, task_create)
THUMB_FN(0xe059dc92, task_create_ex)
DATA_PTR( 0x4118, task_max)

/** File I/O **/
THUMB_FN(0xe0579faa, _FIO_CreateFile)
THUMB_FN(0xe0579ef8, _FIO_OpenFile)
THUMB_FN(0xe057a750, FIO_CloseFile)
THUMB_FN(0xe057a382, _FIO_ReadFile)
THUMB_FN(0xe057a534, _FIO_WriteFile)
THUMB_FN(0xe057a476, FIO_SeekSkipFile)
THUMB_FN(0xe057a2ea, _FIO_RemoveFile)
THUMB_FN(0xe057b34e, _FIO_RenameFile)
THUMB_FN(0xe057b7d6, _FIO_CreateDirectory)
THUMB_FN(0xe057bc30, _FIO_FindFirstEx)
THUMB_FN(0xe057bd2c, FIO_FindNextEx)
THUMB_FN(0xe057bdee, FIO_FindClose)
THUMB_FN(0xe057b9ba, FIO_Flush)
THUMB_FN(0xe057a8ea, _FIO_GetFileSize64)
THUMB_FN(0xe057a234, _FIO_CreateFileSC)  // "CreateSC": create + FSUEnterSpeedClass; MovWriter's create
THUMB_FN(0xe057a810, _FIO_CloseFileSC)   // "CloseSC"(fd, drive 0 = A, 1 = B): close + FSUClearSpeedClass

/** Bitmap **/
DATA_PTR(0x78c78, bmp_vram_info)  // via EOS RP.

/** Debug messages **/
THUMB_FN(0xe0599848, DryosDebugMsg)

/** Eventprocs (call by name) **/
THUMB_FN(0xe05830b6, call)

/** GUI timers **/
THUMB_FN(0xe03d8ba2, SetHPTimerNextTick)
THUMB_FN(0xe03d8b32, SetHPTimerAfterNow)
THUMB_FN(0xe0584d14, SetTimerAfter)
THUMB_FN(0xe0584dca, CancelTimer)
THUMB_FN(0xe058c174, _alloc_dma_memory)
THUMB_FN(0xe058c168, _free_dma_memory)
THUMB_FN(0xe0360e94, _malloc)
THUMB_FN(0xe0360ecc, _free)

/** Interrupts **/
THUMB_FN(0xe01c54c0,  cli_spin_lock)          /* used in AllocateMemory/FreeMemory and others */
THUMB_FN(0xe00af448,  send_software_interrupt) // int 10 is used by DryOS to sleep/wake cpu.
                                               // Func writes to 0xc1001f00
THUMB_FN(0xdf002c52, _request_RPC) // allows CPU0 or CPU1 to pass a func pointer and param
                                   // to the other for RPC.
                                   // Passing a NULL func pointer, will suspend the other
                                   // CPU until it becomes non-NULL.
                                   // DryOS seems to use this to deliberately sleep a CPU
                                   // in some exceptional cases (e.g. asserts).
                                   //
                                   // Don't call this directly, because if you do,
                                   // and you forget to call clear_RPC_request(),
                                   // the target CPU will repeatedly call the func pointer
                                   // as fast as possible, forever.
                                   // Instead use request_RPC().
THUMB_FN(0xdf002c72,  clear_RPC_request) // reset the request to prevent calling
                                         // the function forever
/** Memory allocation **/
THUMB_FN(0xe058b9b8, _AllocateMemory)                       /* NG AllocateMemory */
THUMB_FN(0xe058bb70, _FreeMemory)                           /* uses the same heap */
THUMB_FN(0xe058b842,  GetMemoryInformation)                 /* called from AllocateMemory */
THUMB_FN(0xe058b816,  GetSizeOfMaxRegion)                   /* same */

/** Memory info **/
THUMB_FN(0xe03653a0, memmap_info)
THUMB_FN(0xe010eb7c, smemShowFix)
THUMB_FN(0xe03926ec, malloc_info)
THUMB_FN(0xe0392784, sysmem_info)

/** EDMAC **/
// Engine::Edmac.c, see include/platform/edmac_channels.h for the channel map.
// None of these are tested on camera yet.
// D8 splits D4/D5 SetEDmac into separate address and size calls (as on 200D),
// and the size call takes the D8 struct edmac_info directly.
THUMB_FN(0xe0580962,  edmac_set_addr)             // (ch, addr): writes +0xA0. 128 callers
THUMB_FN(0xe058096e,  edmac_set_size)             // (ch, struct edmac_info *): writes +0x48..+0x70
THUMB_FN(0xe0580782, _StartEDmac)                 // (ch): reset, then set run bit +0x04; no flags arg
THUMB_FN(0xe05808c6, _AbortEDmac)                 // (ch, cbr, ctx): async, cbr runs from the EDMAC irq
THUMB_FN(0xe0580502, _ConnectWriteEDmac)          // (ch, conn): write channels only, via BoomerSelector
THUMB_FN(0xe05806e4, _ConnectReadEDmac)           // (ch, conn): read channels only, via BoomerVdKick, conn <= 0x18
THUMB_FN(0xe058011c,  RegisterEDmacCompleteCBR)   // (ch, cbr, ctx): cbr table used by irq handler 0xe05802ba
THUMB_FN(0xe058043c,  UnregisterEDmacCompleteCBR) // (ch): exact inverse of the above
THUMB_FN(0xe0581556,  edmac_get_pointer_fw)       // (ch): current transfer address, used by "Mem1 is Not Complete"
THUMB_FN(0xe0580016,  edmac_channel_init)         // (ch): reset + set direction mode; Canon calls it before connecting
THUMB_FN(0xe057ff06,  edmac_read_kick)            // (ch): read channels only, control = 0x12; Canon calls it after StartEDmac

/** ResLock **/
// Engine::EFM_ERSC; LockEntry is 0x24 bytes, resource class = id >> 16
THUMB_FN(0xe057978a,  CreateResLockEntry)         // (resIds, count). 20 callers
THUMB_FN(0xe0579972,  LockEngineResources)        // blocks on "EFM_ERSC_STATIC" semaphore if busy
THUMB_FN(0xe0579a0c,  UnLockEngineResources)
THUMB_FN(0xe057986e,  DeleteResLockEntry)         // Warp::CommonLib.c calls it right after UnLock

/** EDMAC mem -> mem **/
// Engine::MemoryToMemoryEsub5.c: one global copy engine on engine 5,
// read channel 58..63 (5_RD_*) -> write channel 23..25 (5_WR_*),
// connection 0xC2060A + (read ch - 58).  Canon's Vfx path (0xe0080498)
// uses read 61 -> write 24, locked by resIds { 0x5001F, 0x50023 }.
THUMB_FN(0xe0639898,  mem_to_mem_setup_channels)  // ({rd_ch, wr_ch}): init, connect, register internal cbrs
THUMB_FN(0xe063993c,  set_mem_to_mem_cbr)         // (cbr, ctx): fires when both channels complete
THUMB_FN(0xe0639946,  set_default_mem_to_mem_cbr)
THUMB_FN(0xe063996c,  mem_to_mem_set_src_dst)     // ({src, dst})
THUMB_FN(0xe0639986,  mem_to_mem_setup_copy_d8)   // ({src_info, dst_info, mode}); mode -> 0xe0580dd0, 0..3
THUMB_FN(0xe0639952,  mem_to_mem_start)           // start write, start read, kick read
THUMB_FN(0xe0639922,  cleanup_mem_to_mem)         // unregister cbrs, disconnect write channel
THUMB_FN(0xe0630eb6,  pwrmng_wake_devices)        // (desc): Engine::PwrMng.c; Vfx passes 0xe0cf4980,
                                                  // dark-current OB copy (0xe061735e) passes 0xe11753cc
THUMB_FN(0xe0630ee4,  pwrmng_sleep_devices)       // (desc)

/** Misc **/
THUMB_FN(0xe0587590, uart_printf)
THUMB_FN(0xe0061238, vsnprintf)

/** Startup **/
//DATA_PTR(0x, additional_version) // TODO: Seems to be a part of structure now

/** Tasks **/
DATA_PTR(0x4154, task_dispatch_hook)
THUMB_FN(0xe008faa8, task_trampoline)
THUMB_FN(0xe01b765c, _get_task_info_by_id)

/** Recursive locks **/
THUMB_FN(0xe0598e34, CreateRecursiveLock)
THUMB_FN(0xe0577944, AcquireRecursiveLock)
THUMB_FN(0xe0577a0e, ReleaseRecursiveLock)

/** Semaphores **/
THUMB_FN(0xe0599358, create_named_semaphore)
THUMB_FN(0xe05994ce, give_semaphore)
THUMB_FN(0xe0599454, take_semaphore)
THUMB_FN(0xe0599424, take_semaphore_now)

/** GUI **/
DATA_PTR(0x11960, gui_task_list)
THUMB_FN(0xe0557032, SetGUIRequestMode)
THUMB_FN(0xe01dcb18, gui_main_task)
THUMB_FN(0xe03db75a, gui_massive_event_loop)
THUMB_FN(0xe01dcc4a, gui_enqueue_message)
DATA_PTR(0x5488, gui_main_struct)
/* Custom Controls: the function assigned to a button, by Canon's button
 * index (M-Fn = 5), from the movie or still table for the current mode
 * (GUI_GetStillButtonSwapData = FUN_e04efa0e).  Called by FUN_e07eae1a,
 * which gives DlgLiveView's "PRESS_BUTTON(0x%X,%d) Func(%d)"; read over
 * PTP 2026-12-04: up 0x49 (= the logged Func(73)), M-Fn 0x17 when set to
 * movie recording; 0x17 runs FUN_e0844000 ("cstmInvokeMovie"). */
THUMB_FN(0xe07eafcc, GUI_GetButtonSwapData)

/** Dialog API **/
THUMB_FN(0xe0562b32, dialog_redraw)
THUMB_FN(0xe055f3a0, dialog_set_property_str)

/** GUI timers **/
THUMB_FN(0xe069e62e, StartDateTimer)
THUMB_FN(0xe069e6e2, CancelDateTimer)

/** Queue **/
THUMB_FN(0xe057df00, msg_queue_create)
THUMB_FN(0xe057dfc4, msg_queue_receive)
THUMB_FN(0xe057e122, msg_queue_post)
THUMB_FN(0xe057e158, msg_queue_count)

/** Memory **/
THUMB_FN(0xe0663838, AllocateMemoryResource)
THUMB_FN(0xe0663866, AllocateContinuousMemoryResource)
THUMB_FN(0xe0663894, FreeMemoryResource)
THUMB_FN(0xe0586524, AddMemoryChunk)
THUMB_FN(0xe05865a8, GetFirstChunkFromSuite)
THUMB_FN(0xe0586dc8, GetNextMemoryChunk)
THUMB_FN(0xe058636a, GetMemoryAddressOfMemoryChunk)
THUMB_FN(0xe0586774, DeleteMemorySuite)
THUMB_FN(0xe0586a00, CreateMemorySuite)
THUMB_FN(0xe0586046, CreateMemoryChunk)
// SRM use disabled via CONFIG_MEMORY_SRM_NOT_WORKING
// MovRecResource.c MRAlloc(pool, size, align, file, line): "MRAlloc(%x,%d) : %s(%d)",
// asserts OUT_OF_SPACE; for movrec_mem.c (CONFIG_MEMORY_SRM_MOVREC)
THUMB_FN(0xe0264fdc, MovRecAlloc)

/** Uncategorized **/
DATA_PTR(0x14684, sd_device)
THUMB_FN(0xe0818adc, _LoadCalendarFromRTC)
THUMB_FN(0xe08f942e, ErrForCamera_handler)
THUMB_FN(0xe087f92c, ErrCardForLVApp_handler) // "DlgErrCard.c DELETE_DIALOG_REQUEST"; no DlgLiveViewError.c on D8,
                                              // this generic card error dialog is the closest; mlv_lite emergency stop

THUMB_FN(0xe0599c42,  dm_set_store_level)

/** Properties **/
THUMB_FN(0xe058c8dc, _prop_cleanup)
/* PTP: registers a vendor operation handler (Canon's own: 0x9052...).
 * Third argument is a notify flag here, not a priv pointer; ML passes 0.
 * Returns 0x17 until Canon's list exists, 0x13 if already registered. */
THUMB_FN(0xe026843e, ptp_register_handler)

/** DMA copy: System::HPCopy.c, a pool of Xdmac channels ("[HPC ERROR]
 * Nothing DMA ch now!", as on 1100D); synchronous (dst, src, size) **/
THUMB_FN(0xe028ce8a, dma_memcpy)

/** CR3 encoder (Algs::AlgsMgr.c), src/crx_enc.c **/
THUMB_FN(0xe06662f6, algs_start_encode)         // (jobs, n <= 3, cbr, ctx): posts event 2 to AlgsMgr
THUMB_FN(0xe0666872, algs_free_enc_buffer)      // (handle, 0, 0): posts event 4
/** Sound input (Canon's voice memo client, FileMgr::Voice_Hardware.c) **/
THUMB_FN(0xe03b884e, SoundDevInOpen)            // (params): rate/bits/channels, ring, complete cbr(ctx, info) every 0.5 s
THUMB_FN(0xe03b8932, SoundDevInStart)
THUMB_FN(0xe03b894e, SoundDevInStop)            // stop cbr follows
THUMB_FN(0xe03b896a, SoundDevInClose)
THUMB_FN(0xe06666ba, algs_start_decode)         // StartDecodeForInner(sample, size, out, out_pitch_px, x, y, cmp1, cmp1_size, cbr, ctx, 0, 0): posts event 0
THUMB_FN(0xe0666778, algs_get_encode_data)      // (handle, &n, &addrs, &sizes): handle[6..8]; 7 if bad signature ("mvrGetCRXEncodeDataCBR")
THUMB_FN(0xe058c332, prop_register_slave)
THUMB_FN(0xe058c400, _prop_request_change)
/* electronic level: logs "GUI_SetRollingPitchingLevelStatus Status(%d)"
 * ("..(%d) skip!" if unchanged); requests PROP_ROLLING_PITCHING_LEVEL
 * (0x80030039, literal 0x80030044 - 0xb) with 6 bytes, the first = the
 * argument (0 on, 1 off), as ML's electronic_level.c expects.  Callers
 * FUN_e0788cd0 / FUN_e0788fce (Canon's level display) */
THUMB_FN(0xe0570c3a, GUI_SetRollingPitchingLevelStatus)
/* debug eventproc "lv_set_fixed_movie" (table at 0xE151797C): (&v) logs
 * "SetFixedMovie(%d)", sets PROP_FIXED_MOVIE = v and 0x8004001C = v ? 2 : 1;
 * LiveView changes mode only at its next start (lv_mode.c) */
THUMB_FN(0xe04fdda0, lv_set_fixed_movie)
/* Canon's getter (prop, &ptr, &len), 0 = found.  d8_modes reads
 * PROP_MOVIE_PARAM's value with it at start-up: module property handlers
 * only see changes, not the current value (they are added after Canon
 * delivered the current values to ML's registration).  Other ports leave
 * it commented out as possibly unsafe; it's used once, from a task. */
THUMB_FN(0xe058c9c6, prop_get_value)

/**
 * Things needed for CONFIG_COMPOSITOR_XCM / CONFIG_XCM_DEDICATED_LAYER
 * Via EOS RP as it uses later XCM variant than R
 */
THUMB_FN(0xe027640c, refreshVrmsSurface)           // Now called VMIX_TransferRectangleToVram
DATA_PTR(   0x11ad8, display_refresh_needed)        // Easy to spot in refreshVrmsSurface()
DATA_PTR(   0x78b74, RENDERER_LayersMetadata)
THUMB_FN(0xe009acba, XCM_SetSourceSurface)         // XCM/XOC functions have nice debug strings
THUMB_FN(0xe009af70, XCM_GetSourceSurface)
THUMB_FN(0xe009afa4, XCM_SetSourceArea)
THUMB_FN(0xe027679a, XOC_SetLayerEnable)
DATA_PTR(   0x78ce8, _pXCM)

/**
 * General FEATURE_VRAM_RGBA stubs
 *
 * _rgb_vram_info is a pointer to first Canon RGBA buffer (GUI).
 * On M6II this is set up by RENDERER_InitializeScreen(), after MARVs are created:
 * '_rgb_vram_info = RENDERER_LayersMetadata[0];'
 */
//THUMB_FN(0xe01a1366, RENDERER_InitializeScreen)   // by debug message. Not used in code, left for reference above.
THUMB_FN(0xe017cef0, XimrExe)                      // In RefreshVrmsSurface, just before "XimrExe" debug message
DATA_PTR(    0x11ac4, winsys_sem)                   // Used in RefreshVrmsSurface around XimrExe call
DATA_PTR(   0x11a8c, _rgb_vram_info)


/** App handlers **/
/**
 * Those can usually be found by looking at function address passed to
 * WINSYS_CreateDialogBox(), usually after a debug message.
 */
THUMB_FN(0xe0520974, PlayMain_handler)
THUMB_FN(0xe06ef5b0, ShootOlcApp_handler)
THUMB_FN(0xe0433e4c, LiveViewApp_handler)
THUMB_FN(0xe03a06ca, PlayMovieGuideApp_handler)
DATA_PTR(0xf0b4, LiveViewApp_dialog)

// Not used at this moment
//THUMB_FN(0xe0524ad8, DISP_SetHighLight)

/** Audio **/
THUMB_FN(0xe02df628, AprocCtrl_GetLevelPeak)            // [APROC] Level[%x,%x][%x,%x]; out u16[8], mode 2 = stereo

/** Xdmac scatter-gather (System::HPCopy pool, Peripheral::Xdmac(Transfer).c) **/
THUMB_FN(0xe028ce4e, hpc_pool_get)                  // -> entry (entry[0] = Xdmac channel), marks it busy; 0 if none
THUMB_FN(0xe028d410, hpc_pool_release)              // (entry)
THUMB_FN(0xe030be86, xdmac_desc_prep)               // (desc): zeroes words 4-9 of a 0x28-byte {dst, src, size, flags} descriptor
THUMB_FN(0xe0332f36, xdmac_transfer_async)          // ({ch, desc[], n} *, 1, cbr, ctx, 0); n <= 8; -2 if the channel is busy
