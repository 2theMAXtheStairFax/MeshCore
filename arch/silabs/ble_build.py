# XIAO MG24 with the core's "BLE (Silabs)" stack, following its boards.txt recipe.
from os.path import join

Import("env")

board = env.BoardConfig()
FRAMEWORK = env.PioPlatform().get_package_dir("framework-arduino-silabs")
CORE = join(FRAMEWORK, "cores", "gecko")
VARIANT = join(FRAMEWORK, "variants", "xiao_mg24")
STACK = join(VARIANT, "ble_silabs")

BLE_LIBS = [
    "libbgapi_core.a", "libbgcommon.a", "libble_bgapi_gatt_client.a", "libble_bgapi_gatt_server.a",
    "libble_bgapi.a", "libble_host_accept_list_stub.a", "libble_host_hal_series2.a", "libble_host_hci.a",
    "libble_host.a", "libble_system.a", "libbondingdb.a", "liblinklayer.a",
    "librail_efr32xg24_gcc_release.a",
]


def header(name):
    return '\\"%s\\"' % name


machine = ["-mthumb", "-mcpu=%s" % board.get("build.mcu"), "-mfpu=fpv5-sp-d16", "-mfloat-abi=hard"]

env.ProcessUnFlags("-flto")
env.Append(
    ASFLAGS=machine,
    ASPPFLAGS=["-x", "assembler-with-cpp"],
    CFLAGS=["-std=c18"],
    CXXFLAGS=["-std=gnu++17", "-fno-exceptions", "-fno-rtti"],
    CCFLAGS=machine + [
        "-fno-lto", "-c", "-g", "-w", "-Os", "-fdata-sections", "-ffunction-sections", "-fomit-frame-pointer",
        "-imacros", "sl_gcc_preinclude.h", "-mcmse", "--specs=nano.specs",
        "-idirafter", join(CORE, "api"),
    ],
    CPPDEFINES=[
        ("F_CPU", board.get("build.f_cpu")),
        ("ARDUINO", 10607),
        ("ARDUINO_SILABS", '\\"3.0.0\\"'),
        "ARDUINO_ARCH_SILABS", "ARDUINO_SILABS_GECKO", "ARDUINO_XIAO_MG24", "ARDUINO_BOARD_XIAO_MG24",
        "ARDUINO_SILABS_STACK_BLE_SILABS",
        ("NUM_LEDS", 1), ("NUM_HW_SERIAL", 2), ("NUM_HW_SPI", 2), ("NUM_HW_I2C", 2), ("NUM_DAC_HW", 2),
        ("ARDUINO_MAIN_TASK_STACK_SIZE", 2048),
        ("EFR32MG24B220F1536IM48", 1),
        ("SL_APP_PROPERTIES", 1),
        ("HARDWARE_BOARD_DEFAULT_RF_BAND_2400", 1),
        ("HARDWARE_BOARD_SUPPORTS_1_RF_BAND", 1),
        ("HARDWARE_BOARD_SUPPORTS_RF_BAND_2400", 1),
        ("HFXO_FREQ", 39000000),
        ("SL_BOARD_NAME", header("BRD4187C")),
        ("SL_BOARD_REV", header("A01")),
        ("configNUM_SDK_THREAD_LOCAL_STORAGE_POINTERS", 2),
        ("SL_COMPONENT_CATALOG_PRESENT", 1),
        ("MBEDTLS_CONFIG_FILE", header("sl_mbedtls_config.h")),
        ("MBEDTLS_PSA_CRYPTO_CONFIG_FILE", header("psa_crypto_config.h")),
        ("SL_RAIL_LIB_MULTIPROTOCOL_SUPPORT", 0),
        ("SL_RAIL_UTIL_PA_CONFIG_HEADER", header("sl_rail_util_pa_config.h")),
        ("SLI_RADIOAES_REQUIRES_MASKING", 1),
    ],
    CPPPATH=[
        CORE,
        join(CORE, "api", "deprecated"),
        join(CORE, "api", "deprecated-avr-comp", "avr"),
        VARIANT,
        join(STACK, "include"),
    ],
    LINKFLAGS=machine + [
        "-fno-lto", "--specs=nano.specs",
        '-Wl,-Map="%s"' % join("${BUILD_DIR}", "${PROGNAME}.map"),
        "-Wl,--gc-sections",
        "-Wl,--no-warn-rwx-segments",
        "-Wl,--wrap=_malloc_r",
        "-Wl,--wrap=_free_r",
        "-Wl,--wrap=_calloc_r",
        "-Wl,--wrap=_realloc_r",
    ],
    LIBSOURCE_DIRS=[join(FRAMEWORK, "libraries")],
)

env.Replace(LDSCRIPT_PATH=join(STACK, "linkerfile.ld"))

archives = " ".join('"%s"' % join(STACK, lib) for lib in BLE_LIBS)
env.Prepend(_LIBFLAGS="-Wl,--whole-archive ")
env.Append(_LIBFLAGS=' "%s" -Wl,--end-group -Wl,--start-group -Wl,--no-whole-archive %s '
           "-lstdc++ -lgcc -lc -lm -lnosys -lsupc++" % (join(STACK, "gsdk.a"), archives))

env.Prepend(LIBS=[
    env.BuildLibrary(join("$BUILD_DIR", "FrameworkArduinoVariant"), VARIANT),
    env.BuildLibrary(join("$BUILD_DIR", "FrameworkArduino"), CORE),
])
