# Open-source Gowin build Makefile for Sipeed Tang Nano 9K (oss-cad-suite)
BOARD       := tangnano9k
DEVICE      := GW1NR-LV9QN88PC6/I5
FAMILY      := GW1N-9C
TOP         := TangNano9K_Top

OSS_CAD     ?= $(HOME)/.local/oss-cad-suite
BIN         := $(if $(wildcard $(OSS_CAD)/bin/yosys),$(OSS_CAD)/bin,)
TOOL        = $(if $(BIN),$(BIN)/$1,$1)

RTL_DIR     := ../Flight Controller.srcs/sources_1/new
RTL_FILES   := \
	Arming_FSM.v \
	CRC_Checker.v \
	Debouncer.v \
	Delayed_Debouncer_FSM.v \
	Drone_Top.v \
	ESP32_RX_Controller.v \
	ESP32_TX_Controller.v \
	Failsafe_Controller.v \
	FIFO_Buffer.v \
	Motor_PWM_4CH.v \
	Steroid_PWM.v \
	timer_input.v \
	UART_FIFO_Top.v \
	UART_Receiver.v \
	UART_Transmitter.v \
	Watchdog_Timer.v

CST         := TangNano9K.cst
BUILD_DIR   := out
YS          := $(BUILD_DIR)/synth.ys
JSON        := $(BUILD_DIR)/$(TOP).json
PNR_JSON    := $(BUILD_DIR)/$(TOP)_pnr.json
FS          := $(BUILD_DIR)/$(TOP).fs

.PHONY: all build sram flash clean

all: build

build: $(FS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(YS): TangNano9K_Top.v | $(BUILD_DIR)
	@rm -f $@
	@echo 'read_verilog -sv "TangNano9K_Top.v"' >> $@
	@for f in $(RTL_FILES); do echo "read_verilog -sv \"$(RTL_DIR)/$$f\"" >> $@; done
	@echo "synth_gowin -top $(TOP) -json $(JSON)" >> $@

$(JSON): $(YS)
	$(call TOOL,yosys) -s $(YS)

$(PNR_JSON): $(JSON) $(CST)
	$(call TOOL,nextpnr-himbaechel) --json $(JSON) --write $(PNR_JSON) --device $(DEVICE) --vopt family=$(FAMILY) --vopt cst=$(CST)

$(FS): $(PNR_JSON)
	$(call TOOL,gowin_pack) -d $(FAMILY) -o $(FS) $(PNR_JSON)

# Upload to SRAM (fast, volatile)
sram: $(FS)
	$(call TOOL,openFPGALoader) -b $(BOARD) $(FS)

# Flash to external SPI flash (persistent)
flash: $(FS)
	$(call TOOL,openFPGALoader) -b $(BOARD) -f $(FS)

clean:
	rm -rf $(BUILD_DIR)
