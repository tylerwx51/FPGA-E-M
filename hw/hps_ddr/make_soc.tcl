# qsys-script --script=make_soc.tcl   (run from hw/hps_ddr/, see Makefile)
#
# Builds soc_system.qsys: one clock source (clk_0) plus the Cyclone V HPS
# (hps_0) with only the FPGA-to-SDRAM bridge enabled:
#   f2h_sdram0 = Avalon-MM Read-Only, 256-bit  (4 read FIFOs, 1 command port)
#   f2h_sdram1 = Avalon-MM Write-Only, 256-bit (4 write FIFOs, 1 command port)
# Both ports are clocked by clk_0 (the FPGA feeds its own clock into clk_clk).
# No H2F / F2H / LW AXI bridges, no HPS peripherals, no interrupts.
#
# DDR3 parameters (2x MT41K256M16 = 1 GB, 32-bit, 400 MHz, 1 rank) are copied
# from the hps_0 instance of Terasic's DE10-Nano GHRD soc_system.qsys (same
# values in three independent copies of that GHRD on GitHub:
# Verdvana/DE10_Nano_GHRD, miscellaneousbits/DE10_NANO_SOC_FB,
# rsarwar87/de10-nano-ghrd-fb) and cross-checked against mainline U-Boot's
# board/terasic/de10-nano/qts/sdram_config.h (tRFC 120 ck = 300 ns,
# tREFI 3120 ck = 7.8 us, tRCD/tRP 6 ck = 13.75 ns, tRAS 14 ck = 35 ns,
# CL = CWL = 7, tFAW 15 ck, 15 row / 10 col / 3 bank bits, ODT on writes).

package require -exact qsys 18.0

create_system soc_system
set_project_property DEVICE_FAMILY "Cyclone V"
set_project_property DEVICE 5CSEBA6U23I7

# ---- clock / reset --------------------------------------------------------
add_instance clk_0 clock_source
set_instance_parameter_value clk_0 clockFrequency 100000000.0
set_instance_parameter_value clk_0 clockFrequencyKnown true
set_instance_parameter_value clk_0 resetSynchronousEdges DEASSERT
set_interface_property clk EXPORT_OF clk_0.clk_in
set_interface_property reset EXPORT_OF clk_0.clk_in_reset

# ---- HPS --------------------------------------------------------------------
add_instance hps_0 altera_hps

# Only parameters that exist in this IP version and are user-settable.
proc hps_set {name value} {
    if {[lsearch -exact [get_instance_parameters hps_0] $name] < 0} {
        send_message warning "hps_0 has no parameter $name, skipped"
        return
    }
    set_instance_parameter_value hps_0 $name $value
}

# FPGA interfaces: nothing but the two f2sdram ports.
hps_set F2S_Width            0
hps_set S2F_Width            0
hps_set LWH2F_Enable         false
hps_set MPU_EVENTS_Enable    false
hps_set GP_Enable            false
hps_set DEBUGAPB_Enable      false
hps_set STM_Enable           false
hps_set CTI_Enable           false
hps_set TPIUFPGA_Enable      false
hps_set BOOTFROMFPGA_Enable  false
hps_set HLGPI_Enable         false
hps_set F2SINTERRUPT_Enable  false
hps_set S2FCLK_COLDRST_Enable    false
hps_set S2FCLK_PENDINGRST_Enable false
hps_set F2SCLK_DBGRST_Enable     false
hps_set F2SCLK_WARMRST_Enable    false
hps_set F2SCLK_COLDRST_Enable    false
hps_set S2FCLK_USER0CLK_Enable   false
hps_set S2FCLK_USER1CLK_Enable   false
hps_set S2FCLK_USER2CLK_Enable   false
hps_set F2SCLK_PERIPHCLK_Enable  false
hps_set F2SCLK_SDRAMCLK_Enable   false
foreach p [get_instance_parameters hps_0] {
    if {[string match S2FINTERRUPT_*_Enable $p]} { hps_set $p false }
}

hps_set F2SDRAM_Type  [list "Avalon-MM Read-Only" "Avalon-MM Write-Only"]
hps_set F2SDRAM_Width [list 256 256]

# HPS SDRAM (DE10-Nano GHRD hps_0 values)
foreach {name value} {
    AC_PACKAGE_DESKEW                        {false}
    ADDR_ORDER                               {0}
    BYTE_ENABLE                              {true}
    CALIBRATION_MODE                         {Skip}
    CFG_DATA_REORDERING_TYPE                 {INTER_BANK}
    CFG_REORDER_DATA                         {true}
    CFG_TCCD_NS                              {2.5}
    CTL_AUTOPCH_EN                           {false}
    CTL_CMD_QUEUE_DEPTH                      {8}
    CTL_CSR_ENABLED                          {false}
    CTL_DEEP_POWERDN_EN                      {false}
    CTL_DYNAMIC_BANK_ALLOCATION              {false}
    CTL_DYNAMIC_BANK_NUM                     {4}
    CTL_ECC_AUTO_CORRECTION_ENABLED          {false}
    CTL_ECC_ENABLED                          {false}
    CTL_ENABLE_BURST_INTERRUPT               {false}
    CTL_ENABLE_BURST_TERMINATE               {false}
    CTL_HRB_ENABLED                          {false}
    CTL_LOOK_AHEAD_DEPTH                     {4}
    CTL_SELF_REFRESH_EN                      {false}
    CTL_USR_REFRESH_EN                       {false}
    CTL_ZQCAL_EN                             {false}
    DAT_DATA_WIDTH                           {32}
    DISCRETE_FLY_BY                          {true}
    DQS_DQSN_MODE                            {DIFFERENTIAL}
    FORCE_DQS_TRACKING                       {AUTO}
    HPS_PROTOCOL                             {DDR3}
    MEM_ASR                                  {Manual}
    MEM_ATCL                                 {Disabled}
    MEM_AUTO_LEVELING_MODE                   {true}
    MEM_BANKADDR_WIDTH                       {3}
    MEM_BL                                   {OTF}
    MEM_BT                                   {Sequential}
    MEM_CK_PHASE                             {0.0}
    MEM_CK_WIDTH                             {1}
    MEM_CLK_EN_WIDTH                         {1}
    MEM_CLK_FREQ                             {400.0}
    MEM_CLK_FREQ_MAX                         {800.0}
    MEM_COL_ADDR_WIDTH                       {10}
    MEM_CS_WIDTH                             {1}
    MEM_DLL_EN                               {true}
    MEM_DQ_PER_DQS                           {8}
    MEM_DQ_WIDTH                             {32}
    MEM_DRV_STR                              {RZQ/6}
    MEM_FORMAT                               {DISCRETE}
    MEM_GUARANTEED_WRITE_INIT                {false}
    MEM_IF_BOARD_BASE_DELAY                  {10}
    MEM_IF_DM_PINS_EN                        {true}
    MEM_IF_DQSN_EN                           {true}
    MEM_IF_SIM_VALID_WINDOW                  {0}
    MEM_INIT_EN                              {false}
    MEM_MIRROR_ADDRESSING                    {0}
    MEM_NUMBER_OF_DIMMS                      {1}
    MEM_NUMBER_OF_RANKS_PER_DEVICE           {1}
    MEM_NUMBER_OF_RANKS_PER_DIMM             {1}
    MEM_PD                                   {DLL off}
    MEM_RANK_MULTIPLICATION_FACTOR           {1}
    MEM_ROW_ADDR_WIDTH                       {15}
    MEM_RTT_NOM                              {RZQ/6}
    MEM_RTT_WR                               {Dynamic ODT off}
    MEM_SRT                                  {Normal}
    MEM_TCL                                  {7}
    MEM_TFAW_NS                              {37.5}
    MEM_TINIT_US                             {500}
    MEM_TMRD_CK                              {4}
    MEM_TRAS_NS                              {35.0}
    MEM_TRCD_NS                              {13.75}
    MEM_TREFI_US                             {7.8}
    MEM_TRFC_NS                              {300.0}
    MEM_TRP_NS                               {13.75}
    MEM_TRRD_NS                              {7.5}
    MEM_TRTP_NS                              {7.5}
    MEM_TWR_NS                               {15.0}
    MEM_TWTR                                 {4}
    MEM_USER_LEVELING_MODE                   {Leveling}
    MEM_VENDOR                               {Other}
    MEM_VOLTAGE                              {1.5V DDR3}
    MEM_WTCL                                 {7}
    PACKAGE_DESKEW                           {false}
    RATE                                     {Full}
    REF_CLK_FREQ                             {25.0}
    SPEED_GRADE                              {7}
    TIMING_BOARD_AC_EYE_REDUCTION_H          {0.0}
    TIMING_BOARD_AC_EYE_REDUCTION_SU         {0.0}
    TIMING_BOARD_AC_SKEW                     {0.02}
    TIMING_BOARD_AC_SLEW_RATE                {1.0}
    TIMING_BOARD_AC_TO_CK_SKEW               {0.0}
    TIMING_BOARD_CK_CKN_SLEW_RATE            {2.0}
    TIMING_BOARD_DELTA_DQS_ARRIVAL_TIME      {0.0}
    TIMING_BOARD_DELTA_READ_DQS_ARRIVAL_TIME {0.0}
    TIMING_BOARD_DERATE_METHOD               {AUTO}
    TIMING_BOARD_DQS_DQSN_SLEW_RATE          {2.0}
    TIMING_BOARD_DQ_EYE_REDUCTION            {0.0}
    TIMING_BOARD_DQ_SLEW_RATE                {1.0}
    TIMING_BOARD_DQ_TO_DQS_SKEW              {0.0}
    TIMING_BOARD_ISI_METHOD                  {AUTO}
    TIMING_BOARD_MAX_CK_DELAY                {0.6}
    TIMING_BOARD_MAX_DQS_DELAY               {0.6}
    TIMING_BOARD_READ_DQ_EYE_REDUCTION       {0.0}
    TIMING_BOARD_SKEW_BETWEEN_DIMMS          {0.05}
    TIMING_BOARD_SKEW_BETWEEN_DQS            {0.02}
    TIMING_BOARD_SKEW_CKDQS_DIMM_MAX         {0.01}
    TIMING_BOARD_SKEW_CKDQS_DIMM_MIN         {-0.01}
    TIMING_BOARD_SKEW_WITHIN_DQS             {0.02}
    TIMING_BOARD_TDH                         {0.0}
    TIMING_BOARD_TDS                         {0.0}
    TIMING_BOARD_TIH                         {0.0}
    TIMING_BOARD_TIS                         {0.0}
    TIMING_TDH                               {125}
    TIMING_TDQSCK                            {400}
    TIMING_TDQSCKDL                          {1200}
    TIMING_TDQSCKDM                          {900}
    TIMING_TDQSCKDS                          {450}
    TIMING_TDQSH                             {0.35}
    TIMING_TDQSQ                             {120}
    TIMING_TDQSS                             {0.25}
    TIMING_TDS                               {50}
    TIMING_TDSH                              {0.2}
    TIMING_TDSS                              {0.2}
    TIMING_TIH                               {250}
    TIMING_TIS                               {175}
    TIMING_TQH                               {0.38}
    TIMING_TQHS                              {300}
    TIMING_TQSH                              {0.38}
    USE_MEM_CLK_FREQ                         {false}
} {
    hps_set $name $value
}

# ---- connections / exports -------------------------------------------------
add_connection clk_0.clk hps_0.f2h_sdram0_clock
add_connection clk_0.clk hps_0.f2h_sdram1_clock

set_interface_property memory     EXPORT_OF hps_0.memory
set_interface_property f2h_sdram0 EXPORT_OF hps_0.f2h_sdram0_data
set_interface_property f2h_sdram1 EXPORT_OF hps_0.f2h_sdram1_data
set_interface_property h2f_reset  EXPORT_OF hps_0.h2f_reset
if {[lsearch -exact [get_instance_interfaces hps_0] hps_io] >= 0} {
    set_interface_property hps_io EXPORT_OF hps_0.hps_io
}

save_system soc_system.qsys
