# ============================================================================
# NLC Lab Arm - top-level Makefile
#
#   make user NAME=alice      create users/alice/ (README, Makefile, src/example.cpp)
#   make deluser NAME=alice   delete users/alice/ (asks you to type the name to confirm)
#   make users                list user workspaces
#   make compile              build every user's programs
#   make clean                delete every build/ folder (users + ESP32)
#   make esp32-flash          compile + flash the native IMU firmware (see ESP32/README.md)
#   make esp32-flash-ino      compile + flash the Arduino .ino version instead
#   make clear-faults         forget saved bad IMU channels on the ESP32 (also: remove-faults)
#   make imu_monitor          live view of the arm/wrist/base IMU data
# ============================================================================

USERS := $(patsubst users/%/Makefile,%,$(wildcard users/*/Makefile))

.PHONY: help user deluser users compile clean esp32-flash esp32-flash-ino clear-faults remove-faults imu_monitor

help:
	@sed -n '2,12p' Makefile | sed 's/^# \{0,1\}//'

user:
	@if [ -z "$(NAME)" ]; then echo "Usage: make user NAME=<yourname>"; exit 1; fi
	@case "$(NAME)" in *[!A-Za-z0-9_-]*) echo "NAME may only use letters, digits, _ and -"; exit 1;; esac
	@if [ -e "users/$(NAME)" ]; then echo "users/$(NAME) already exists."; exit 1; fi
	@mkdir -p users/$(NAME)/src
	@echo 'include ../common.mk' > users/$(NAME)/Makefile
	@cp templates/example.cpp users/$(NAME)/src/example.cpp
	@sed 's/__NAME__/$(NAME)/g' templates/user_README.md > users/$(NAME)/README.md
	@echo "Created users/$(NAME)/  ->  cd users/$(NAME) && make compile"

# Deletes the WHOLE workspace (src/ included). Non-interactive: add CONFIRM=$(NAME).
deluser:
	@if [ -z "$(NAME)" ]; then echo "Usage: make deluser NAME=<name>"; exit 1; fi
	@case "$(NAME)" in *[!A-Za-z0-9_-]*) echo "Invalid NAME"; exit 1;; esac
	@if [ ! -f "users/$(NAME)/Makefile" ]; then echo "No workspace users/$(NAME)/"; exit 1; fi
	@echo "This permanently deletes users/$(NAME)/ ($$(find users/$(NAME)/src -type f | wc -l) file(s) in src/)."
	@if [ "$(CONFIRM)" = "$(NAME)" ]; then ans="$(NAME)"; \
	 else printf "Type '$(NAME)' to confirm: "; read ans; fi; \
	 if [ "$$ans" = "$(NAME)" ]; then rm -rf "users/$(NAME)" && echo "Deleted users/$(NAME)/"; \
	 else echo "Cancelled."; exit 1; fi

users:
	@echo $(USERS)

compile:
	@for u in $(USERS); do echo "== $$u"; $(MAKE) --no-print-directory -C users/$$u compile || exit 1; done

clean:
	@for u in $(USERS); do $(MAKE) --no-print-directory -C users/$$u clean; done
	@$(MAKE) --no-print-directory -C ESP32 clean

esp32-flash:
	@$(MAKE) --no-print-directory -C ESP32 flash

esp32-flash-ino:
	@$(MAKE) --no-print-directory -C ESP32 flash-ino

clear-faults remove-faults imu_monitor:
	@$(MAKE) --no-print-directory -C ESP32 $@
