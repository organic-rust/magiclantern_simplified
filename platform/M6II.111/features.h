#define FEATURE_VRAM_RGBA

#define CONFIG_COMPOSITOR_XCM
#define CONFIG_COMPOSITOR_DEDICATED_LAYER
#define CONFIG_COMPOSITOR_XCM_V2
// Don't Click Me menu looks to be intended as a place
// for devs to put custom code in debug.c run_test(),
// and allowing triggering from a menu context.
#define FEATURE_DONT_CLICK_ME

#define FEATURE_SHOW_SHUTTER_COUNT
#define FEATURE_SHOW_CMOS_TEMPERATURE    // image sensor (PROP_IMAGE_TEMP)

// working but incomplete, some allocators don't report
// anything yet as they're faked / not yet found
#define FEATURE_SHOW_FREE_MEMORY

#define CONFIG_TSKMON
#define FEATURE_SHOW_TASKS
#define FEATURE_SHOW_CPU_USAGE
#define FEATURE_SHOW_GUI_EVENTS

//#define CONFIG_ADDITIONAL_VERSION
#define FEATURE_SCREENSHOT

#define CONFIG_STATE_OBJECT_HOOKS
#define CONFIG_LIVEVIEW
#define FEATURE_POWERSAVE_LIVEVIEW

// enable global draw
#define FEATURE_GLOBAL_DRAW
#define FEATURE_CROPMARKS

// Overlays.  The measuring ones read the raw stream in LiveView (Mem1, the
// sensor head, before Canon's gains / WB / shading; in movie mode too, see
// CONFIG_RAW_LV_OVERLAYS_IN_MOVIE) and fall back to Canon's developed YUV
// where it isn't there: zebras, spotmeter, histogram, waveform, false color
// ("RAW exposure" palette), focus peaking.  The vectorscope is chroma: YUV.
// Not FEATURE_ZEBRA_FAST: DIGIC 4/5 zebra registers (0xC0F140cc).
#define FEATURE_ZEBRA
#define FEATURE_RAW_ZEBRAS
#define FEATURE_FOCUS_PEAK
#define FEATURE_SPOTMETER
#define FEATURE_RAW_SPOTMETER
#define FEATURE_FALSE_COLOR
#define FEATURE_HISTOGRAM
#define FEATURE_RAW_HISTOGRAM
#define FEATURE_WAVEFORM
#define FEATURE_VECTORSCOPE
// Magic Zoom from the raw stream into ML's overlay (zebra.c,
// CONFIG_RAW_MAGIC_ZOOM): Canon's HD buffer, which the YUV one copies
// from, isn't known on DIGIC 8
#define FEATURE_MAGIC_ZOOM
// Canon's level sensor (CONFIG_ELECTRONIC_LEVEL, internals.h)
#define FEATURE_LEVEL_INDICATOR
// debug: overlay loop frame rate
#define FEATURE_SHOW_OVERLAY_FPS

// Enable remapping ROM pages to RAM
#define CONFIG_SGI_HANDLERS
#define CONFIG_MMU_REMAP
// one static remap page fits (generic_mmu_space; more BSS hung boot):
// up to 4 more from the heap, 128 kB each, when a module asks before
// patching (patch_mmu.c mmu_reserve_remap_pages)
#define CONFIG_MMU_REMAP_EXTRA_PAGES 4

// enable for testing gui structure changes
//#define CONFIG_RESTORE_AFTER_FORMAT

// We can't yet rely on image capture.  Cam crashes due to null pointer,
// I think?  If it fails to AF lock, for example.
#define CONFIG_IMAGE_CAPTURE_NOT_WORKING

#define FEATURE_PICSTYLE

// raw video via mlv_lite; FEATURE_PICSTYLE above is also required
#define CONFIG_RAW_LIVEVIEW
#define CONFIG_PROP_REQUEST_CHANGE

// Fast disk logging
#define FEATURE_DISK_LOG

// This should be fine on all D8
#define CONFIG_CRASH_LOG

#define CONFIG_AUTOBACKUP_ROM

#undef CONFIG_ADDITIONAL_VERSION

// audio level meters in the LiveView top bar (audio-common.c), fed from
// Canon's peak meter (m6ii_audio_level, function_overrides.c)
#define FEATURE_AUDIO_METERS
