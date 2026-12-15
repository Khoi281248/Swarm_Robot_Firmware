#!/usr/bin/env bash
# Build and flash one robot: the STM32 over the ST-LINK (SWD, connector J3),
# the ESP32-C3 over the robot's USB-C port. Plug in one robot at a time.
#
#   ./flash_robot.sh               build both firmwares, flash both chips
#   ./flash_robot.sh --stm-only    only the STM32 (--esp-only: only the ESP32)
#   ./flash_robot.sh --no-build    flash the last build (e.g. the next robot)
#   ./flash_robot.sh --build-only  build, flash nothing
#   ./flash_robot.sh --backup      save both chips' flash to backups/ first
#   ./flash_robot.sh --monitor     follow the ESP32 log afterwards (Ctrl+] quits)
#
# Environment:
#   ESP_PORT       ESP32 port (default: the only Espressif USB port connected)
#   STLINK_SERIAL  ST-LINK to use (default: the only one connected)
#   STM_PRESET     STM32 CMake preset: Debug (default) or Release
#   IDF_EXPORT     ESP-IDF v6.1 export.sh, when not in ~/.espressif or ~/esp
#
# The ESP32 build takes the router SSID / password and the server IP from
# esp32/sdkconfig.local (never committed). When it is missing, the script
# copies the template esp32/sdkconfig.local.temp there and stops: replace
# every <...> in it, then run again. ESP-IDF reads it only when it creates
# esp32/sdkconfig: after changing it, delete esp32/sdkconfig (the script
# stops when the two disagree).

set -euo pipefail

ROOT=$(cd "$(dirname "$0")" && pwd)
STM=$ROOT/stm32
ESP=$ROOT/esp32
BACKUP=$ROOT/backups
STM_PRESET=${STM_PRESET:-Debug}
STM_BUILD=$STM/build/$STM_PRESET
STM_BIN=$STM_BUILD/STM32_Swarm_Robot.bin
STM_FLASH=0x08000000
STM_UID_ADDR=0x1FFFF7E8	# 96 bit unique ID (RM0008, 30.2)
ESP_BUILD=$ESP/build
STAMP=$(date +%Y%m%d_%H%M%S)

do_stm=1 do_esp=1 build=1 flash=1 backup=0 monitor=0
for arg in "$@"; do
	case $arg in
	--stm-only) do_esp=0 ;;
	--esp-only) do_stm=0 ;;
	--no-build) build=0 ;;
	--build-only) flash=0 ;;
	--backup) backup=1 ;;
	--monitor) monitor=1 ;;
	-h | --help) sed -n '2,/^$/{s/^# \{0,1\}//;p}' "$0"; exit 0 ;;
	*) echo "unknown argument '$arg', see --help" >&2; exit 2 ;;
	esac
done
if [ $do_stm = 0 ] && [ $do_esp = 0 ]; then
	echo "--stm-only and --esp-only together: give neither to do both" >&2
	exit 2
fi

step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
warn() { printf '\033[33mwarning:\033[0m %s\n' "$*" >&2; }
die() { printf '\033[31merror:\033[0m %s\n' "$*" >&2; exit 1; }

# Run a command with its output in a log; show the end of the log on failure
quiet() {
	local log=$1
	shift
	mkdir -p "$(dirname "$log")"
	if ! "$@" >"$log" 2>&1; then
		tail -n 40 "$log" >&2
		die "failed, full log: $log"
	fi
}

# All bytes 0xFF: erased flash
blank() { [ "$(LC_ALL=C tr -d '\377' <"$1" | wc -c)" -eq 0 ]; }

# ---- STM32 -----------------------------------------------------------------

# st-flash of some distributions logs every SWD access at DEBUG level; the
# per page progress lines are dropped too
stlink() {
	st-flash ${STLINK_SERIAL:+--serial "$STLINK_SERIAL"} "$@" 2>&1 |
		{ grep -vE ' DEBUG |^-> Flash page|pages written$|^$' || true; }
}

# Check the ST-LINK and the STM32 behind it; sets STM_UID
stm_find() {
	command -v st-flash >/dev/null || die "st-flash not found (package stlink)"
	local probe n f
	probe=$(st-info --probe 2>/dev/null || true)
	n=$(sed -n 's/^Found \([0-9]*\) stlink.*/\1/p' <<<"$probe")
	[ "${n:-0}" -gt 0 ] || die "no ST-LINK on USB"
	if [ -n "${STLINK_SERIAL:-}" ]; then
		grep -q "serial: *$STLINK_SERIAL\$" <<<"$probe" ||
			die "no ST-LINK with serial $STLINK_SERIAL:$(grep 'serial:' <<<"$probe")"
	elif [ "$n" -gt 1 ]; then
		die "$n ST-LINKs connected, pick one: STLINK_SERIAL=<serial> $0 ...
$(grep 'serial:' <<<"$probe")"
	fi
	f=$(mktemp)
	if ! stlink read "$f" $STM_UID_ADDR 12 >/dev/null; then
		rm -f "$f"
		die "the STM32 does not answer: robot powered? ST-LINK on J3?
If SWD is off in the firmware: SW3 (BOOT0) = 1, press SW1, flash, SW3 = 0"
	fi
	STM_UID=$(od -A n -t x1 "$f" | tr -d ' \n')
	rm -f "$f"
	echo "STM32 $STM_UID"
}

stm_build() {
	step "STM32: build ($STM_PRESET)"
	command -v arm-none-eabi-gcc >/dev/null ||
		die "arm-none-eabi-gcc not in PATH (GNU Tools for STM32)"
	quiet "$STM_BUILD/flash_robot.log" stm_cmake
	grep -E '^ *(FLASH|RAM):' "$STM_BUILD/flash_robot.log" ||
		echo "up to date, $(wc -c <"$STM_BIN" | tr -d ' ') bytes"
}

stm_cmake() {
	(cd "$STM" && cmake --preset "$STM_PRESET" && cmake --build --preset "$STM_PRESET")
}

stm_backup() {
	local f=$BACKUP/stm32_${STM_UID}_$STAMP.bin
	step "STM32: backup"
	mkdir -p "$BACKUP"
	stlink read "$f" $STM_FLASH 0x10000 | grep -v INFO || true
	[ -s "$f" ] || die "STM32 read failed"
	if blank "$f"; then
		rm "$f"
		echo "flash is blank, nothing saved"
	else
		echo "saved $f"
	fi
}

stm_flash() {
	[ -f "$STM_BIN" ] || die "$STM_BIN missing: build first"
	step "STM32: flash $STM_PRESET over ST-LINK"
	stlink --reset write "$STM_BIN" $STM_FLASH ||
		die "st-flash failed (see above)"
	echo "Keep the robot still for 2 s: IMU gyro bias calibration"
}

# ---- ESP32 -----------------------------------------------------------------

idf_env() {
	if command -v idf.py >/dev/null && [ -n "${IDF_PATH:-}" ]; then
		return
	fi
	local s
	for s in "${IDF_EXPORT:-}" "$HOME/.espressif/tools/activate_idf_v6.1.sh" \
		"$HOME/esp/esp-idf-v6.1/export.sh"; do
		[ -n "$s" ] && [ -f "$s" ] || continue
		set +eu
		# shellcheck disable=SC1090
		. "$s" >/dev/null 2>&1
		set -eu
		if command -v idf.py >/dev/null; then
			return
		fi
	done
	die "ESP-IDF v6.1 not found: IDF_EXPORT=/path/to/esp-idf/export.sh $0 ..."
}

# Pick the ESP32 port; sets ESP_PORT_SEL and ROBOT_MAC (the robot's ID on the
# server: the USB serial number of the ESP32-C3 is its Wi-Fi station MAC)
esp_find() {
	local ports l
	if [ -n "${ESP_PORT:-}" ]; then
		[ -e "$ESP_PORT" ] || die "$ESP_PORT does not exist"
		ESP_PORT_SEL=$ESP_PORT
	else
		ports=(/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*)
		[ -e "${ports[0]}" ] ||
			die "no ESP32 on USB: plug in the robot's USB-C port, or set ESP_PORT"
		[ ${#ports[@]} -eq 1 ] ||
			die "${#ports[@]} ESP32 connected, pick one: ESP_PORT=<port> $0 ...$(printf '\n  %s' "${ports[@]}")"
		ESP_PORT_SEL=${ports[0]}
	fi
	ROBOT_MAC=unknown
	for l in /dev/serial/by-id/usb-Espressif_*; do
		[ "$(readlink -f "$l")" = "$(readlink -f "$ESP_PORT_SEL")" ] || continue
		l=${l##*_}
		l=${l%-if*}
		ROBOT_MAC=$(tr -d : <<<"$l" | tr A-F a-f)
	done
	echo "ESP32 $ROBOT_MAC on $ESP_PORT_SEL"
}

cfg_value() { sed -n "s/^$1=\"\{0,1\}\([^\"]*\)\"\{0,1\}\$/\1/p" "$ESP/sdkconfig"; }

# sdkconfig.local must exist, be filled in and be in sdkconfig, and sdkconfig
# must be the robot firmware
esp_check_config() {
	local cfg=$ESP/sdkconfig loc=$ESP/sdkconfig.local line
	if [ ! -f "$loc" ]; then
		cp "$loc.temp" "$loc" && chmod 600 "$loc" ||
			die "esp32/sdkconfig.local is missing, and so is its template esp32/sdkconfig.local.temp"
		die "esp32/sdkconfig.local was missing, created from esp32/sdkconfig.local.temp:
replace every <...> in it (router SSID / password, server IP), then run again"
	fi
	if grep -q '^CONFIG_[A-Z0-9_]*="<' "$loc"; then
		die "esp32/sdkconfig.local still has template values, replace every <...>:
$(sed -n 's/^\(CONFIG_[A-Z0-9_]*\)="<.*/  \1/p' "$loc")"
	fi
	[ -f "$cfg" ] || return 0	# the build creates it from the defaults and .local
	while IFS= read -r line || [ -n "$line" ]; do
		case $line in CONFIG_*=*) ;; *) continue ;; esac
		grep -qxF -- "$line" "$cfg" ||
			die "${line%%=*} differs between esp32/sdkconfig and esp32/sdkconfig.local:
delete esp32/sdkconfig to rebuild it from sdkconfig.defaults + sdkconfig.local"
	done <"$loc"
	if grep -q '^CONFIG_SWARM_PROTO_TEST=y' "$cfg"; then
		die "esp32/sdkconfig is the protocol test firmware (CONFIG_SWARM_PROTO_TEST): delete it"
	fi
}

esp_build() {
	step "ESP32: build"
	idf_env
	quiet "$ESP_BUILD/flash_robot.log" idf.py -C "$ESP" -B "$ESP_BUILD" \
		-D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.local" build
	esp_check_config
	grep 'binary size' "$ESP_BUILD/flash_robot.log" || true
	local server
	server=$(cfg_value CONFIG_SWARM_SERVER_IP)
	echo "router \"$(cfg_value CONFIG_SWARM_ROUTER_SSID)\", server http://$server:$(cfg_value CONFIG_SWARM_SERVER_PORT)"
	if command -v ip >/dev/null && ! ip -4 -o addr show | grep -qF "inet $server/"; then
		warn "the server IP $server is not this computer's: run server/swarm_server.py there"
	fi
}

esp_tool() {
	python -m esptool --chip esp32c3 -p "$ESP_PORT_SEL" -b 460800 "$@"
}

esp_backup() {
	local f=$BACKUP/esp32_${ROBOT_MAC}_$STAMP.bin
	step "ESP32: backup (4 MB, ~30 s)"
	idf_env
	mkdir -p "$BACKUP"
	esp_tool --after hard-reset read-flash 0 ALL "$f" >/dev/null ||
		die "ESP32 read failed"
	if blank "$f"; then
		rm "$f"
		echo "flash is blank, nothing saved"
	else
		echo "saved $f"
	fi
}

esp_flash() {
	[ -f "$ESP_BUILD/flash_args" ] || die "the ESP32 is not built yet"
	step "ESP32: flash over $ESP_PORT_SEL"
	idf_env
	(cd "$ESP_BUILD" && esp_tool --before default-reset --after hard-reset \
		write-flash @flash_args) ||
		die "esptool failed. Cannot connect: hold SW4 (BOOT), press and release SW2 (RESET), release SW4, retry"
}

# ---- main ------------------------------------------------------------------

if [ $build = 1 ] && [ $do_esp = 1 ]; then	# before anything is built
	esp_check_config
fi
if [ $flash = 1 ]; then	# find the robot before spending time on the builds
	step "Robot"
	if [ $do_stm = 1 ]; then stm_find; fi
	if [ $do_esp = 1 ]; then esp_find; fi
fi
if [ $build = 1 ]; then
	if [ $do_stm = 1 ]; then stm_build; fi
	if [ $do_esp = 1 ]; then esp_build; fi
fi
[ $flash = 1 ] || exit 0

if [ $backup = 1 ]; then
	if [ $do_stm = 1 ]; then stm_backup; fi
	if [ $do_esp = 1 ]; then esp_backup; fi
fi
if [ $do_stm = 1 ]; then stm_flash; fi
if [ $do_esp = 1 ]; then esp_flash; fi

step "Done"
[ $do_stm = 1 ] && echo "STM32 $STM_UID: $(basename "$STM_BIN") ($STM_PRESET)"
if [ $do_esp = 1 ]; then
	echo "ESP32 $ROBOT_MAC: on the server as /robot/$ROBOT_MAC"
	if [ $monitor = 1 ]; then
		exec idf.py -C "$ESP" -B "$ESP_BUILD" -p "$ESP_PORT_SEL" monitor
	fi
fi
