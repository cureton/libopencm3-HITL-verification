# The regression bench's probes: which debug probe reaches each board, so
# with several plugged in each make reaches the right board. Part of the
# regression suite's definition, so it is tracked; another bench edits it
# or overrides it on the make command line (PROBE=, PROBE_SERIAL=,
# STLINK_PID=). The settings are explained in rig.mk.example.
# ST-LINK USB product IDs:
#   0x3748  ST-LINK/V2 and its clones
#   0x374b  ST-LINK/V2-1, as on Nucleo boards (also usable for an external
#           board through its SWD header, CN4 jumpers off)
#   0x3752  ST-LINK/V2-1, later firmware (the stand-alone ones on this bench)

weact-stm32f103-bluepill-plus_STLINK_PID   := 0x3752
weact-stm32f446-coreboard_STLINK_PID       := 0x374b
stm32f446/weact-stm32f446-coreboard_PROBE := cmsis-dap
stm32f446/weact-stm32f446-coreboard_PROBE_SERIAL := E2DF8F06687D
weact-stm32h503-coreboard_STLINK_PID       := 0x3752
st-nucleo-f446ze_STLINK_PID                := 0x374b
st-nucleo-f446ze-otg_STLINK_PID            := 0x374b


# The F103 BluePill Plus on an ST-LINK/V2-1 (since 2026-12-19; before
# that a WCH-Link, CMSIS-DAP).
stm32f103/weact-stm32f103-bluepill-plus_PROBE_SERIAL := 066AFF505365775067222320

# WeAct G030F6 core board on the third ST-LINK/V2-1 (2026-12-19).
stm32g030/weact-stm32g030-coreboard_PROBE_SERIAL := 0670FF505365775067223254
# Second F405 board (UID 00400038 34355110 33373230), ST-LINK/V2-1 ...2051.
# The first F405 (UID 00190034 ...) was on ST-LINK ...2245.
stm32f405/weact-stm32f405-coreboard_PROBE_SERIAL := 066CFF505365775067222051

# F411 USB host setup (2026-12-19), each board on its own ST-LINK/V2-1:
# the host board (UID 006F0037 ..., PA9 to 5 V) on ...1548, and the
# device-side Black Pill (UID 003A0023 ...), both as the usb-core DUT and
# as the reference MSC device, on ...3157.
stm32f411/weact-stm32f411-blackpill-otg_PROBE_SERIAL := 066AFF505785705067131548
stm32f411/weact-stm32f411-blackpill-otg_STLINK_PID   := 0x3752
stm32f411/weact-stm32f411-blackpill_PROBE_SERIAL     := 0673FF505365775067223157
stm32f411/weact-stm32f411-blackpill_STLINK_PID       := 0x3752
reference-hw/weact-stm32f411-blackpill_PROBE_SERIAL  := 0673FF505365775067223157
reference-hw/weact-stm32f411-blackpill_STLINK_PID    := 0x3752

# WeAct H503 core board (UID 00450066 33325115 36353937) on ST-LINK/V2-1 ...1437.
stm32h503/weact-stm32h503-coreboard_PROBE_SERIAL := 0669FF505365775067221437
