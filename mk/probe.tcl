# Debug probe setup shared by every <processor>/tools/*.cfg. Before
# sourcing this, the chip config sets STLINK_MODE: "hla" (the ST-LINK's
# own SWD mode, enough for chips with the core on AP0) or "dap" (ST-LINK
# in DAP mode, for chips that need another access port, e.g. the H5).
#
# PROBE (from mk/rules.mk or flash.sh; stlink when unset):
#   stlink     ST-LINK/V2 or later. STLINK_PID picks one by USB product ID
#              when more than one is plugged in (see mk/rig.mk.example).
#   cmsis-dap  any CMSIS-DAP probe (v1 or v2), e.g. a WCH-Link in ARM
#              mode (1a86:8012) or a Black Pill running CMSIS-DAP firmware.
#              OpenOCD takes the first one it finds.

if { ![info exists PROBE] || $PROBE eq "" } { set PROBE stlink }

switch -- $PROBE {
	stlink {
		if { $STLINK_MODE eq "dap" } {
			source [find interface/stlink-dap.cfg]
		} else {
			source [find interface/stlink.cfg]
		}
		if { [info exists STLINK_PID] && $STLINK_PID ne "" } {
			if { $STLINK_MODE eq "dap" } {
				st-link vid_pid 0x0483 $STLINK_PID
			} else {
				hla_vid_pid 0x0483 $STLINK_PID
			}
		}
		if { $STLINK_MODE eq "dap" } {
			transport select dapdirect_swd
		} else {
			transport select hla_swd
		}
	}
	cmsis-dap {
		adapter driver cmsis-dap
		transport select swd
	}
	default {
		error "PROBE=$PROBE: use stlink or cmsis-dap"
	}
}
