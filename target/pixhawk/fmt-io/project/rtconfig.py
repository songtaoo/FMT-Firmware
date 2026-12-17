import os

# toolchains options
ARCH='arm'
CPU='cortex-m3'
CROSS_TOOL='gcc'
# build version: debug or release
BUILD = 'release'

# Select the Droneer X6 IO board with FMT_IO_BOARD=droneer_x6.
IO_BOARD = os.getenv('FMT_IO_BOARD', 'pixhawk')
if IO_BOARD not in ('pixhawk', 'droneer_x6'):
    raise ValueError('Unsupported FMT_IO_BOARD: ' + IO_BOARD)
TARGET_NAME = 'fmt_io_droneer_x6' if IO_BOARD == 'droneer_x6' else 'fmt_io'

standalone = os.getenv('FMT_IO_STANDALONE', '0') == '1'
if standalone:
    if IO_BOARD != 'droneer_x6':
        raise ValueError('Standalone IO is for Droneer X6 only')
    TARGET_NAME += '_swd_08000000'

#device options
STM32_TYPE = 'STM32F10X_MD'

# cross_tool provides the cross compiler
# EXEC_PATH is the compiler execute path, for example, CodeSourcery, Keil MDK, IAR
if  CROSS_TOOL == 'gcc':
	PLATFORM 	= 'gcc'
	EXEC_PATH 	= 'your-compiler-path'
else:
    print('================ERROR============================')
    print('Not support %s yet!' % CROSS_TOOL)
    print('=================================================')
    exit(0)

if os.getenv('RTT_EXEC_PATH'):
	EXEC_PATH = os.getenv('RTT_EXEC_PATH')

if PLATFORM == 'gcc':
    # toolchains
    PREFIX = 'arm-none-eabi-'
    CC = PREFIX + 'gcc'
    AS = PREFIX + 'gcc'
    AR = PREFIX + 'ar'
    LINK = PREFIX + 'gcc'
    TARGET_EXT = 'axf'
    SIZE = PREFIX + 'size'
    OBJDUMP = PREFIX + 'objdump'
    OBJCPY = PREFIX + 'objcopy'

    DEVICE = ' -mcpu=cortex-m3 -mthumb -ffunction-sections -fdata-sections'
    CFLAGS = DEVICE + ' --specs=nano.specs -DUSE_STDPERIPH_DRIVER -DSTM32F10X_MD -Dgcc'
    AFLAGS = ' -c' + DEVICE + ' -x assembler-with-cpp'
    LFLAGS = DEVICE + ' -nostartfiles --specs=nano.specs -Wl,-no-wchar-size-warning,--gc-sections,-Map=build/' + TARGET_NAME + '.map,-cref,-u,Reset_Handler -T stm32_rom.ld'

    if IO_BOARD == 'droneer_x6':
        # The baseboard schematic specifies STM32F103C8T6 and a 24 MHz HSE.
        # HSE_VALUE is also used by the peripheral clock and baud calculations.
        CFLAGS += ' -DFMT_IO_DRONEER_X6 -DHSE_VALUE=24000000'

    if standalone:
        CFLAGS += ' -DFMT_IO_STANDALONE'
        LFLAGS = LFLAGS.replace('stm32_rom.ld', 'stm32_standalone.ld')
    CPATH = ''
    LPATH = ''

    if BUILD == 'debug':
        CFLAGS += ' -Og -gdwarf-2'
        AFLAGS += ' -gdwarf-2'
    else:
        CFLAGS += ' -O2'

    POST_ACTION = OBJCPY + ' -O binary $TARGET build/' + TARGET_NAME + '.bin\n' + SIZE + ' $TARGET \n'
