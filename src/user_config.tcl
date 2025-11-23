set ::env(DESIGN_NAME) tt_um_ken_ttlc
set ::env(VERILOG_FILES) "\
    $::env(DESIGN_DIR)/tt_um_ken_ttlc.v \
    $::env(DESIGN_DIR)/mc14500b.v \
    $::env(DESIGN_DIR)/shift_reg_io.v \
    $::env(DESIGN_DIR)/ttlc_debug_ctrl.v \
    $::env(DESIGN_DIR)/ttlc_debug_regs.v \
    $::env(DESIGN_DIR)/ttlc_inst_cache.v \
    $::env(DESIGN_DIR)/ttlc_io_mux.v \
    $::env(DESIGN_DIR)/ttlc_io.v \
    $::env(DESIGN_DIR)/ttlc_qqspi.v \
    $::env(DESIGN_DIR)/ttlc_qspi_controller.v \
    $::env(DESIGN_DIR)/uart_autobaud.v \
    $::env(DESIGN_DIR)/uart_brg.v \
    $::env(DESIGN_DIR)/uart_rx8n.v \
    $::env(DESIGN_DIR)/uart_tx8n.v"

# Project area: 2x2 tiles
set ::env(DIE_AREA) "0 0 334.88 225.76"
set ::env(FP_DEF_TEMPLATE) "$::env(DESIGN_DIR)/../tt/def/tt_block_2x2_pg.def"
