# Graph Report - motor_controller  (2026-12-04)

## Corpus Check
- 299 files · ~258,790 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 20 file(s) not represented in the graph (top: .ld 4, .s 4, .icf 4)

## Summary
- 3535 nodes · 7975 edges · 149 communities (132 shown, 17 thin omitted)
- Extraction: 86% EXTRACTED · 13% INFERRED · 0% AMBIGUOUS · INFERRED: 1076 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- CMSIS GCC 内核内建
- ArmClang LTM 内核内建
- ERTC 实时时钟
- GPIO 与栅极驱动
- 主机测试桩头文件
- 校准协议测试
- Flash 与 IAP
- 扫频与电流频响
- Cortex-M4 与 MPU
- ArmClang CMSIS 内建
- 编码器与偏置校准
- USART 串口驱动
- IAR CMSIS 内建
- FOC 数学与滤波
- 芯片中断号表
- I2C 驱动
- 电机配置存储
- CAN 控制器驱动
- 主机测试运行脚本
- DMA 驱动
- 辨识集成测试
- 器件头与看门狗
- 运行时接口与故障
- 通信与电机类型
- 扫频引擎
- SPI 与 I2S
- 对齐状态机测试
- 定时器刹车驱动
- 参数辨识引擎
- 电机运行状态机
- FOC 电流环
- ArmCC CMSIS 内建
- 启动与故障关断
- 外部中断与窗口看门狗
- ADC 驱动核心
- 定时器 DMA 与编码器
- STM32 板级 PWM
- KTH71 磁编 SPI
- 电流测量电路图
- 运放驱动
- 扫频集成测试
- 电角对齐步进
- AT32 板级 PWM
- 校准轮询状态机
- 参数辨识 ISR
- GD32 板级 PWM
- AT32 CAN 端口
- Helium 向量工具
- 采样窗口定时器
- 电角验证预览图
- 单精度向量数学
- 半精度 CMSIS 类型
- SCFG 系统配置
- 扫频 ISR 执行
- DAC 驱动
- 控制模式安全测试
- 协议选择与 CANopen
- CAN 状态寄存器
- 对齐仿真脚本
- 电源控制 PWC
- 定时器初始化
- 对齐与扫频测试脚本
- 电角对齐验证图
- 日志输出
- 扫频传输测试
- CRC 驱动
- CAN-FD 控制写入
- 实际采样电路图
- PID 编解码测试
- 比较器驱动
- CRM 时钟分频
- CRM 时钟标志
- 电角对齐启动测试
- ADC 触发配置
- CAN-FD 命令编解码
- CAN-FD 对齐应答
- CMSIS 向量类型
- ARMv8 PMU
- 对齐活动安全桩
- PWM 同步采样窗口
- ADC 通道初始化测试
- 系统时钟切换
- ADC 外设初始化
- 扫频协议处理
- 扫频记录调度
- CAN-FD 控制协议
- 半精度向量数学
- Ud 电角对齐流程
- 电角实时验证
- 零偏 ADC 测试
- 扫频停止集成
- 辨识准备安全桩
- 电流环中断入口
- 啮合步进仿真图
- 零偏样本同步
- 三环调试流
- 硬件与对齐实现
- 对齐失败回滚
- DSP 内存读写
- CAN-FD 发送轮询
- 控制节拍边界
- 对齐偏移对比图
- 控制模式执行者
- IAP 与辨识命令
- CST 与转矩模式
- CAN-FD 接收匹配
- 速度环积分上限
- 电角对齐命令
- 软硬限速
- 唤醒中途撤力
- 扫频引擎对比
- 使能与模式应答
- 离线参数辨识
- 正反扫角对齐
- 电压限幅缺口
- CAN 接收 FIFO
- ADC 公共初始化
- CAN 滤波器
- 定时器输入捕获
- 辨识准备桩类型
- ArmClang 打包读写
- GCC 打包读写
- GCC 符号扩展旋转
- 定时器外部时钟
- 定时器输出通道
- 相电流校准读数
- 电流采样硬件说明
- PID 计算桩
- CAN 时钟选择
- HICK 时钟分频
- 外设时钟使能
- PLL 时钟配置
- CAN 接收中断
- 采样耗时标记
- 刹车死区配置
- 控制模式线值映射
- ArmClang 打包字
- GCC 打包字
- APB1 时钟分频
- GD32 栅极绑定
- GD32 串口诊断
- 对齐结果类型
- 验证采样类型
- 周期目标指令

## God Nodes (most connected - your core abstractions)
1. `confirm_state` - 147 edges
2. `tmr_type` - 75 edges
3. `IRQn` - 56 edges
4. `can_type` - 52 edges
5. `flag_status` - 49 edges
6. `adc_type` - 49 edges
7. `can_fd_custom_handle_command()` - 43 edges
8. `i2c_type` - 42 edges
9. `usart_type` - 42 edges
10. `motor_runtime()` - 37 edges

## Surprising Connections (you probably didn't know these)
- `IAP_Process()` --calls--> `nvic_system_reset()`  [INFERRED]
  project/APP/comm/protocol/custom/iap_upgrade.c → libraries/drivers/src/at32m412_416_misc.c
- `main()` --calls--> `nvic_vector_table_set()`  [INFERRED]
  project/src/main.c → libraries/drivers/src/at32m412_416_misc.c
- `Ud对齐同步实现记录` --conceptually_related_to--> `KTH7111`  [AMBIGUOUS]
  docs/电角对齐问题排查与修复记录.md → project/README.md
- `Ud对齐同步实现记录` --conceptually_related_to--> `MP6540GU-Z`  [INFERRED]
  docs/电角对齐问题排查与修复记录.md → project/README.md
- `finish()` --calls--> `__DMB()`  [INFERRED]
  project/APP/FOC/foc_calibration.c → libraries/cmsis/cm4/core_support/cmsis_gcc.h

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **低侧电流采样完整性** — docs_s01_低侧电流采样窗口设计与实施_固定低侧采样窗口, docs_s02_三相pwm同步更新设计与实施_三相预装载同步提交, docs_s03_零偏校准新样本同步修复_新样本同步校准 [EXTRACTED 1.00]
- **控制中断单执行者分派** — docs_parameter_identification_单执行者调度, docs_parameter_identification_离线参数辨识, docs_parameter_identification_fsm电角对齐, docs_parameter_identification_foc_sweep_enabled [EXTRACTED 1.00]
- **单播分发确认与延期终态** — docs_can_fd扩展协议_0x7e_command_ack, docs_can_fd通信协议_0x7e与应答队列, docs_parameter_identification_0xab延迟应答, docs_parameter_identification_辨识can命令 [INFERRED 0.85]
- **扫频三模块** — docs_sweep_sweep_engine, docs_sweep_foc_sweep, docs_sweep_sweep_protocol [EXTRACTED 1.00]
- **Ud电角对齐步骤** — docs_ud电角对齐流程分析_cal_method_ud, docs_ud电角对齐流程分析_cal_lock_sample, docs_ud电角对齐流程分析_cal_ud_sweep, docs_ud电角对齐流程分析_行程判向, docs_ud电角对齐流程分析_跟场回零, docs_ud电角对齐流程分析_offset定义 [EXTRACTED 1.00]
- **设备录波与上位机H1** — docs_chirp_host_frf_线性chirp, docs_chirp_host_frf_一拍延迟, docs_chirp_host_frf_原始录波, docs_chirp_host_frf_上位机h1, docs_chirp_host_frf_0xbe_error3 [EXTRACTED 1.00]
- **mask位订阅三环调试帧** — docs_三环调试_电流环, docs_三环调试_速度环, docs_三环调试_位置环, docs_三环调试_0xb8调试流订阅 [EXTRACTED 1.00]
- **电机轴保护与输出轴显示构成限速界面** — docs_电机轴硬限速与电流软限速_电机轴硬限速, docs_电机轴硬限速与电流软限速_电流软限速, docs_电机轴硬限速与电流软限速_输出轴换算 [EXTRACTED 1.00]
- **扫角、最短角差与失败回滚实现新Ud对齐** — docs_电角度对齐分析与修复_正反扫角, docs_电角度对齐分析与修复_最短角差, docs_电角度对齐分析与修复_失败回滚, docs_电角度对齐分析与修复_新ud流程 [EXTRACTED 1.00]
- **电角、角差与机械位移同一行程对照** — docs_align_verification_result_电角曲线, docs_align_verification_result_角差曲线, docs_align_verification_result_机械位移曲线 [INFERRED 0.95]
- **Phase 3 engage check of ideal pi step versus measured step** — docs_align_simulation_engage_theta_open_lock, docs_align_simulation_engage_theta_pi_ideal, docs_align_simulation_engage_theta_pi_measured, docs_align_simulation_engage_d_ideal, docs_align_simulation_engage_d_meas [EXTRACTED 1.00]
- **Ud-align offset comparison of auto 2.800 rad and manual 3.193 rad** — docs_align_simulation_offset, docs_align_simulation_offset_auto_offset, docs_align_simulation_offset_manual_offset, docs_align_simulation_offset_lock_point_error, docs_align_simulation_offset_full_turn_theta_elec, docs_align_simulation_offset_dq_coupling [EXTRACTED 1.00]
- **最短角差 = 反馈 − 目标** — docs_verification_preview_error_series, docs_verification_preview_feedback_series, docs_verification_preview_target_series [EXTRACTED 1.00]
- **通过结论与三幅验证曲线** — docs_verification_preview_pass_result, docs_verification_preview_elec_angle_chart, docs_verification_preview_shortest_error_chart, docs_verification_preview_shaft_displacement_chart [EXTRACTED 1.00]
- **Figure 2 current measurement circuit** — project_doc_images_current_measurement_circuit_sx, project_doc_images_current_measurement_circuit_lss, project_doc_images_current_measurement_circuit_i_load, project_doc_images_current_measurement_circuit_x9200_load_branch, project_doc_images_current_measurement_circuit_matched_network, project_doc_images_current_measurement_circuit_x1_elements, project_doc_images_current_measurement_circuit_bridging_element, project_doc_images_current_measurement_circuit_matched_center_node, project_doc_images_current_measurement_circuit_differential_amplifier, project_doc_images_current_measurement_circuit_inverting_input, project_doc_images_current_measurement_circuit_noninverting_input, project_doc_images_current_measurement_circuit_output_series_elements, project_doc_images_current_measurement_circuit_sox, project_doc_images_current_measurement_circuit_i_so, project_doc_images_current_measurement_circuit_r_ref, project_doc_images_current_measurement_circuit_v_ref, project_doc_images_current_measurement_circuit_v_sout [EXTRACTED 1.00]
- **Equation (1) voltage conversion** — project_doc_images_current_measurement_circuit_equation_1, project_doc_images_current_measurement_circuit_v, project_doc_images_current_measurement_circuit_v_term, project_doc_images_current_measurement_circuit_r_term, project_doc_images_current_measurement_circuit_i_out, project_doc_images_current_measurement_circuit_scale_9200 [EXTRACTED 1.00]
- **Sense output current and voltage equations** — project_doc_images_current_measurement_circuit_sense_output_equations, project_doc_images_current_measurement_circuit_i_so, project_doc_images_current_measurement_circuit_i_load, project_doc_images_current_measurement_circuit_scale_9200, project_doc_images_current_measurement_circuit_v_so, project_doc_images_current_measurement_circuit_v_ref, project_doc_images_current_measurement_circuit_r_ref [EXTRACTED 1.00]

## Communities (149 total, 17 thin omitted)

### Community 0 - "CMSIS GCC 内核内建"
Cohesion: 0.03
Nodes (131): __CLREX(), __CLZ(), __cmsis_start(), __disable_fault_irq(), __disable_irq(), __enable_fault_irq(), __enable_irq(), __get_APSR() (+123 more)

### Community 1 - "ArmClang LTM 内核内建"
Cohesion: 0.03
Nodes (114): __CLZ(), __disable_fault_irq(), __disable_irq(), __enable_fault_irq(), __enable_irq(), __get_APSR(), __get_BASEPRI(), __get_CONTROL() (+106 more)

### Community 2 - "ERTC 实时时钟"
Cohesion: 0.06
Nodes (83): error_status, ertc_alarm_sbs_mask_type, ertc_alarm_type, ertc_alarm_value_type, ertc_am_pm_type, ertc_cal_direction_type, ertc_cal_output_select_type, ertc_dst_operation_type (+75 more)

### Community 3 - "GPIO 与栅极驱动"
Cohesion: 0.05
Nodes (57): gpio_drive_type, gpio_init_type, gpio_mode_type, gpio_mux_sel_type, gpio_output_type, gpio_pins_source_type, gpio_pull_type, gpio_type (+49 more)

### Community 4 - "主机测试桩头文件"
Cohesion: 0.04
Nodes (20): pwm_duties_in_range(), main(), main(), reference_defaults(), change(), erase_raw(), memory(), read_raw() (+12 more)

### Community 5 - "校准协议测试"
Cohesion: 0.05
Nodes (47): mc_start_electrical_verification(), cal_alignment_active(), cal_alignment_begin(), cal_alignment_on_disarm(), cal_alignment_prepare(), cal_alignment_result(), cal_alignment_step(), cal_verification_prepare() (+39 more)

### Community 6 - "Flash 与 IAP"
Cohesion: 0.05
Nodes (46): flash_status_type, flash_boot_memory_extension_mode_enable(), flash_byte_program(), flash_crc_calibrate(), flash_epp_set(), flash_extension_memory_slib_enable(), flash_fap_enable(), flash_fap_high_level_enable() (+38 more)

### Community 7 - "扫频与电流频响"
Cohesion: 0.06
Nodes (51): Chirp采集与上位机频响, 0xBE返回未编译, A9状态AC能力尾, dex-con线性Chirp, stm32-servo-drive电流Chirp, 原始电流对录波, 周期线性Chirp, 电流采样审查 (+43 more)

### Community 8 - "Cortex-M4 与 MPU"
Cohesion: 0.06
Nodes (60): __DMB(), __DSB(), __ISB(), ITM_CheckChar(), ITM_ReceiveChar(), ITM_SendChar(), __NVIC_ClearPendingIRQ(), NVIC_DecodePriority() (+52 more)

### Community 9 - "ArmClang CMSIS 内建"
Cohesion: 0.05
Nodes (67): __CLZ(), __disable_fault_irq(), __disable_irq(), __enable_fault_irq(), __enable_irq(), __get_APSR(), __get_BASEPRI(), __get_CONTROL() (+59 more)

### Community 10 - "编码器与偏置校准"
Cohesion: 0.06
Nodes (46): kth71_cs_t, KTH71_InitCS(), axis_direction(), electrical_angle(), encoder_estimate_velocity(), encoder_get_shaft_debug(), encoder_init(), encoder_update() (+38 more)

### Community 11 - "USART 串口驱动"
Cohesion: 0.07
Nodes (60): confirm_state, usart_break_bit_num_type, usart_clock_phase_type, usart_clock_polarity_type, usart_data_bit_num_type, usart_de_polarity_type, usart_hardware_flow_control_type, usart_identification_bit_num_type (+52 more)

### Community 12 - "IAR CMSIS 内建"
Cohesion: 0.06
Nodes (51): __CLZ(), __get_APSR(), __get_MSPLIM(), __get_PSPLIM(), __iar_u32(), __iar_uint16_read(), __iar_uint16_write(), __iar_uint32_read() (+43 more)

### Community 13 - "FOC 数学与滤波"
Cohesion: 0.08
Nodes (29): lpf1_blend(), lpf1_init(), lpf1_reset(), lpf1_update(), lpf2_init(), angle_delta_pm_pi(), clarke_transform(), foc_fabs() (+21 more)

### Community 14 - "芯片中断号表"
Cohesion: 0.04
Nodes (56): IRQn, ADC1_2_IRQn, BusFault_IRQn, CAN1_ERR_IRQn, CAN1_RX_IRQn, CAN1_STAT_IRQn, CAN1_TX_IRQn, CMP2_1_IRQn (+48 more)

### Community 15 - "I2C 驱动"
Cohesion: 0.07
Nodes (51): i2c_addr2_mask_type, i2c_address_mode_type, i2c_dma_request_type, i2c_reload_stop_mode_type, i2c_smbus_alert_set_type, i2c_smbus_mode_type, i2c_start_mode_type, i2c_timeout_detcet_type (+43 more)

### Community 16 - "电机配置存储"
Cohesion: 0.07
Nodes (32): motor_config_apply_default_pid_only(), motor_config_blob_build(), motor_config_blob_parse(), motor_config_checksum32(), motor_config_clear_storage(), motor_config_has_storage(), motor_config_init(), motor_config_load() (+24 more)

### Community 17 - "CAN 控制器驱动"
Cohesion: 0.08
Nodes (51): can_abort_transmit_type, can_bittime_type, can_clear_stb_type, can_error_type, can_mode_type, can_rearbitration_times_type, can_rxbuf_overflow_mode_type, can_stb_transmit_mode_type (+43 more)

### Community 18 - "主机测试运行脚本"
Cohesion: 0.08
Nodes (3): run(), check(), compile_test()

### Community 19 - "DMA 驱动"
Cohesion: 0.07
Nodes (48): dma_channel_type, dma_dir_type, dma_init_type, dma_memory_data_size_type, dma_peripheral_data_size_type, dma_priority_level_type, dma_type, dmamux_channel_type (+40 more)

### Community 20 - "辨识集成测试"
Cohesion: 0.06
Nodes (27): cal_alignment_active(), cal_alignment_begin(), cal_alignment_on_disarm(), cal_alignment_prepare(), cal_alignment_result(), cal_alignment_step(), cal_verification_prepare(), cal_verification_result() (+19 more)

### Community 21 - "器件头与看门狗"
Cohesion: 0.05
Nodes (32): INT16, INT32, INT8, s16, s32, s8, sc16, sc32 (+24 more)

### Community 22 - "运行时接口与故障"
Cohesion: 0.10
Nodes (38): can_fd_custom_period_report(), can_fd_codec_rad_s_to_vel_q7_rpm(), can_fd_codec_rad_to_pos_q7(), motor_fault_check_shaft_speed(), motor_fault_clear_latched(), motor_fault_clear_status(), motor_fault_is_latched(), motor_fault_latched_get() (+30 more)

### Community 23 - "通信与电机类型"
Cohesion: 0.09
Nodes (6): comm_can_rx_isr(), comm_poll(), comm_rx_dispatch(), comm_send_wrapper(), comm_set_node_id_filter(), VoFaDisUart()

### Community 24 - "扫频引擎"
Cohesion: 0.10
Nodes (28): phase_step(), sweep_chirp_frequency(), sweep_chirp_prepare(), sweep_chirp_reset(), sweep_chirp_step(), sweep_sine_phase(), finite_float(), stepped_cycles() (+20 more)

### Community 25 - "SPI 与 I2S"
Cohesion: 0.07
Nodes (42): i2s_audio_protocol_type, i2s_audio_sampling_freq_type, i2s_clock_polarity_type, i2s_data_channel_format_type, i2s_init_type, i2s_operation_mode_type, spi_clock_phase_type, spi_clock_polarity_type (+34 more)

### Community 26 - "对齐状态机测试"
Cohesion: 0.08
Nodes (29): board_get_vbus_and_temp(), cancel_waking(), __disable_irq(), fault_waking(), foc_ident_active(), foc_ident_begin(), foc_ident_on_disarm(), foc_ident_run_isr() (+21 more)

### Community 27 - "定时器刹车驱动"
Cohesion: 0.09
Nodes (39): tmr_blk_config_type, tmr_brk_release_status, tmr_brk_type, tmr_channel1_input_connected_type, tmr_sub_mode_select_type, tmr_type, tmr_blk_default_para_init(), tmr_brk_bidir_enable() (+31 more)

### Community 28 - "参数辨识引擎"
Cohesion: 0.12
Nodes (22): clip(), fail(), finish_l(), finish_rs(), finite_f(), ident_engine_abort(), ident_engine_active(), ident_engine_start() (+14 more)

### Community 29 - "电机运行状态机"
Cohesion: 0.12
Nodes (26): can_fd_custom_require_disabled(), control_mode_is_implemented(), control_mode_is_supported(), control_mode_needs_pwm(), current_sense_init(), current_sense_offset_cal_step(), current_sense_process_sample(), current_sense_run_offset_cal_blocking() (+18 more)

### Community 30 - "FOC 电流环"
Cohesion: 0.13
Nodes (24): foc_apply_voltage(), foc_control_loop(), foc_control_run(), foc_current(), foc_init(), foc_init_filters(), foc_position_speed_ref(), foc_reject_control_mode() (+16 more)

### Community 31 - "ArmCC CMSIS 内建"
Cohesion: 0.09
Nodes (26): __get_APSR(), __get_BASEPRI(), __get_CONTROL(), __get_FAULTMASK(), __get_FPSCR(), __get_IPSR(), __get_MSP(), __get_PRIMASK() (+18 more)

### Community 32 - "启动与故障关断"
Cohesion: 0.08
Nodes (6): eeprom_bind_port(), BusFault_Handler(), cortex_fault_shutdown(), HardFault_Handler(), MemManage_Handler(), UsageFault_Handler()

### Community 33 - "外部中断与窗口看门狗"
Cohesion: 0.06
Nodes (24): flag_status, crm_periph_reset_type, exint_init_type, wwdt_division_type, crm_periph_reset(), dac_reset(), dma_interrupt_flag_get(), ertc_interrupt_flag_get() (+16 more)

### Community 34 - "ADC 驱动核心"
Cohesion: 0.11
Nodes (30): adc_ordinary_oversample_restart_type, adc_preempt_channel_type, adc_type, adc_voltage_monitoring_type, adc_common_ordinary_data_get(), adc_conversion_stop(), adc_conversion_stop_status_get(), adc_convert_fail_auto_abort_enable() (+22 more)

### Community 35 - "定时器 DMA 与编码器"
Cohesion: 0.07
Nodes (30): sub_tmr_input_sel_type, tmr_blk_source_polarity_type, tmr_blk_source_type, tmr_blk_state_type, tmr_brk_polarity_type, tmr_brkin_config_type, tmr_brkin_pol_type, tmr_brkin_src_type (+22 more)

### Community 36 - "STM32 板级 PWM"
Cohesion: 0.11
Nodes (19): board_deinit(), board_fault_emergency_stop_hw(), board_get_gate_hw(), board_get_phase_current(), board_init(), board_uart_get_diag(), board_uart_log_try(), board_uart_tx_try() (+11 more)

### Community 37 - "KTH71 磁编 SPI"
Cohesion: 0.19
Nodes (27): spi_enable(), spi_half_duplex_direction_set(), delay_us(), kth71_bus_lock(), kth71_bus_unlock(), KTH71_GetCalibrationStatus(), KTH71_IsCRCOK(), KTH71_LockReg() (+19 more)

### Community 38 - "电流测量电路图"
Cohesion: 0.15
Nodes (28): Figure 2: Current Measurement Circuit, A/D Converter, Unlabeled bridging element, Differential amplifier, Equation (1), Half-scale ADC code, I_LOAD, I_OUT (+20 more)

### Community 39 - "运放驱动"
Cohesion: 0.14
Nodes (26): op_calibrate_type, op_functional_mode_type, op_gain_type, op_internal_output_type, op_inverting_input_type, op_mode_type, op_non_inverting_input_type, op_trimming_type (+18 more)

### Community 40 - "扫频集成测试"
Cohesion: 0.11
Nodes (13): foc_sweep_on_disarm(), foc_current(), foc_sense_update_timed(), foc_speed_open_control(), motor_disarm(), motor_fault_check_shaft_speed(), motor_fault_is_latched(), motor_fault_raise() (+5 more)

### Community 41 - "电角对齐步进"
Cohesion: 0.23
Nodes (22): advance(), axis_angle(), cal_alignment_active(), cal_alignment_begin(), cal_alignment_on_disarm(), cal_alignment_prepare(), cal_alignment_step(), cal_elec_align_cfg_default() (+14 more)

### Community 42 - "AT32 板级 PWM"
Cohesion: 0.16
Nodes (21): adc_interrupt_enable(), board_deinit(), board_fault_emergency_stop_hw(), board_get_gate_hw(), board_init(), board_uart_get_diag(), board_uart_tx_busy(), current_hw_calibration_begin() (+13 more)

### Community 43 - "校准轮询状态机"
Cohesion: 0.26
Nodes (25): foc_fsm_next_state(), foc_on_fault_latched(), mc_poll(), mc_start_calibration(), mc_stop_identification(), applied_voltage(), deferred_replies(), diagnostic_wire() (+17 more)

### Community 44 - "参数辨识 ISR"
Cohesion: 0.14
Nodes (15): cal_alignment_result(), cal_verification_result(), cal_verification_sample(), admission(), fail(), finite_f(), foc_ident_active(), foc_ident_apply() (+7 more)

### Community 45 - "GD32 板级 PWM"
Cohesion: 0.12
Nodes (13): board_deinit(), board_fault_emergency_stop_hw(), board_get_phase_current(), current_hw_calibration_begin(), current_hw_calibration_read(), current_hw_deinit(), current_hw_init(), pwm_hw_init() (+5 more)

### Community 46 - "AT32 CAN 端口"
Cohesion: 0.14
Nodes (19): can_data_length_type, can_rxbuf_type, can_txbuf_transmit_type, can_rxbuf_read(), can_txbuf_transmit(), can_port_at32_apply_rx_filter(), can_port_at32_init(), can_port_at32_kick_bulk() (+11 more)

### Community 47 - "Helium 向量工具"
Cohesion: 0.14
Nodes (17): arm_mat_cmplx_trans_16bit(), arm_mat_cmplx_trans_32bit(), arm_mat_trans_16bit_2x2(), arm_mat_trans_16bit_3x3_mve(), arm_mat_trans_16bit_4x4_mve(), arm_mat_trans_16bit_generic(), arm_mat_trans_32bit_2x2_mve(), arm_mat_trans_32bit_3x3_mve() (+9 more)

### Community 48 - "采样窗口定时器"
Cohesion: 0.11
Nodes (20): tmr_channel_select_type, tmr_force_output_type, tmr_output_control_mode_type, tmr_polarity_active_type, tmr_channel_enable(), tmr_channel_value_get(), tmr_channel_value_set(), tmr_force_output_set() (+12 more)

### Community 49 - "电角验证预览图"
Cohesion: 0.19
Nodes (23): 电角对齐验证预览, 电角在 0/360 处回绕的先升后降, 误差图左侧偏低橙点, 目标与反馈电角 (0–360°), 目标 270.00° 反馈 269.34° 最短角差 -0.66° 机械位移 +0.00°, 反馈 − 目标, 按极对数期望, 导出 CSV (+15 more)

### Community 50 - "单精度向量数学"
Cohesion: 0.22
Nodes (15): arm_vec_exponent_f32(), __arm_vec_sqrt_q15_neon(), __arm_vec_sqrt_q31_neon(), float32x4_t arm_vec_exponent_f32(), float32x4_t __arm_vec_sqrt_f32_neon(), vdiv_f32(), vexpq_f32(), vlogq_f32() (+7 more)

### Community 51 - "半精度 CMSIS 类型"
Cohesion: 0.09
Nodes (14): any16x4_t, _any16x4_t, f, i, any16x8_t, _any16x8_t, f, i (+6 more)

### Community 52 - "SCFG 系统配置"
Cohesion: 0.12
Nodes (21): scfg_can_timestamp_source_type, scfg_can_type, scfg_ir_polarity_type, scfg_ir_source_type, scfg_mem_map_type, scfg_nrst_rmp_type, scfg_pa11pa12_remap_type, scfg_pins_source_type (+13 more)

### Community 53 - "扫频 ISR 执行"
Cohesion: 0.23
Nodes (14): speed_limit_soft_iq(), allowed(), bounded_us(), finish(), finish_guard(), finite_value(), foc_sweep_run_isr(), foc_sweep_start_recorded() (+6 more)

### Community 54 - "DAC 驱动"
Cohesion: 0.15
Nodes (16): dac_reference_voltage_type, dac_select_type, dac_trigger_type, dac_type, dac_data_output_get(), dac_dma_enable(), dac_enable(), dac_output_enable() (+8 more)

### Community 55 - "控制模式安全测试"
Cohesion: 0.11
Nodes (6): cal_verification_result(), fault_during_wake(), foc_ident_status(), request_during_wake(), stop_during_wake(), wake_ticks()

### Community 56 - "协议选择与 CANopen"
Cohesion: 0.10
Nodes (8): comm_get_active_protocol(), comm_init(), comm_select_protocol_ops(), comm_select_transport_ops(), canopen_on_rx(), canopen_protocol_ops(), can_fd_custom_protocol_ops(), can_port_at32_ops()

### Community 57 - "CAN 状态寄存器"
Cohesion: 0.10
Nodes (20): can_error_state_type, can_filter_code_type, can_filter_mask_type, can_format_type, can_frame_type, can_identifier_type, can_rate_switch_type, can_recv_frame_type (+12 more)

### Community 58 - "对齐仿真脚本"
Cohesion: 0.24
Nodes (15): AlignCase, angle_normalize(), cal_polarity_probe_aligned(), cal_polarity_probe_needs_flip(), engage_delta(), engage_pass(), main(), plot_engaged_step() (+7 more)

### Community 59 - "电源控制 PWC"
Cohesion: 0.12
Nodes (16): pwc_deep_sleep_enter_type, pwc_ldo_output_voltage_type, pwc_pvm_voltage_type, pwc_regulator_type, pwc_sleep_enter_type, pwc_type, pwc_wakeup_pin_polarity_type, pwc_battery_powered_domain_access() (+8 more)

### Community 60 - "定时器初始化"
Cohesion: 0.17
Nodes (19): tmr_brk2_config_type, tmr_clock_division_type, tmr_primary_select_type, tmr_base_init(), tmr_brk2_config(), tmr_brk_filter_value_set(), tmr_clock_source_div_set(), tmr_cnt_dir_set() (+11 more)

### Community 61 - "对齐与扫频测试脚本"
Cohesion: 0.14
Nodes (7): extract(), function(), mc_func(), function(), function(), function(), function()

### Community 62 - "电角对齐验证图"
Cohesion: 0.19
Nodes (18): 电机1当前电角对齐验证图, 机械位移升过60°后接近回零, 参数未改写, 反扫段最短角差回到约0°, 只验证不改方向或零偏, 最大稳态角差16.35°, 电机轴机械位移（非减速输出轴）, 机械位移峰值精确值未标注 (+10 more)

### Community 63 - "日志输出"
Cohesion: 0.14
Nodes (10): fgetc(), fputc(), logger_get_stats(), Logger_GetOutputType(), Logger_Init(), logger_output(), logger_output_uart(), Logger_SetOutputType() (+2 more)

### Community 64 - "扫频传输测试"
Cohesion: 0.18
Nodes (14): can_txbuf_select_type, can_txbuf_type, can_ttcan_txbuf_write(), can_txbuf_write(), can_txbuf_transmit(), commit(), main(), model_send() (+6 more)

### Community 65 - "CRC 驱动"
Cohesion: 0.12
Nodes (8): crc_poly_size_type, crc_reverse_input_type, crc_reverse_output_type, crc_type, crc_poly_size_get(), crc_poly_size_set(), crc_reverse_input_data_set(), crc_reverse_output_data_set()

### Community 66 - "CAN-FD 控制写入"
Cohesion: 0.27
Nodes (14): can_fd_custom_apply_curr(), can_fd_custom_apply_curr_entry(), can_fd_custom_apply_pos(), can_fd_custom_apply_pos_curr_entry(), can_fd_custom_apply_pos_entry(), can_fd_custom_apply_pos_vel_curr_entry(), can_fd_custom_apply_pos_vel_entry(), can_fd_custom_apply_vel() (+6 more)

### Community 67 - "实际采样电路图"
Cohesion: 0.32
Nodes (19): 实际采样电路, +3V3, AGND, C13 100nF/35V, C16 100pF/25V, C17 100pF/25V, C21 100pF/25V, GND (+11 more)

### Community 68 - "PID 编解码测试"
Cohesion: 0.16
Nodes (7): elf_sections(), firmware_pack(), firmware_unpack(), test_cur_pid_ki_scale(), test_default_velocity_pid(), test_doc_example_raw_61(), test_roundtrip_vectors()

### Community 70 - "比较器驱动"
Cohesion: 0.16
Nodes (16): cmp_blanking_type, cmp_hysteresis_type, cmp_init_type, cmp_inverting_type, cmp_non_inverting_type, cmp_polarity_type, cmp_sel_type, cmp_speed_type (+8 more)

### Community 71 - "CRM 时钟分频"
Cohesion: 0.12
Nodes (17): crm_apb2_div_type, crm_auto_step_mode_type, crm_clkout_div1_type, crm_clkout_div2_type, crm_clocks_freq_type, crm_ertc_clock_type, crm_hext_sclk_div_type, crm_periph_clock_lowpower_type (+9 more)

### Community 72 - "CRM 时钟标志"
Cohesion: 0.12
Nodes (14): crm_clkout_select_type, crm_drv_strength_type, crm_battery_powered_domain_reset(), crm_clock_failure_detection_enable(), crm_clock_out_set(), crm_ertc_clock_enable(), crm_flag_get(), crm_hext_bypass() (+6 more)

### Community 73 - "电角对齐启动测试"
Cohesion: 0.24
Nodes (14): mc_start_electrical_alignment(), control_tick(), current_diagnostic(), foreground_overcurrent(), main(), notifications(), notify_reset(), receive_event() (+6 more)

### Community 74 - "ADC 触发配置"
Cohesion: 0.14
Nodes (16): adc_combine_mode_type, adc_common_dma_mode_type, adc_data_align_type, adc_div_type, adc_ordinary_trig_edge_type, adc_ordinary_trig_select_type, adc_oversample_ratio_type, adc_oversample_shift_type (+8 more)

### Community 75 - "CAN-FD 命令编解码"
Cohesion: 0.23
Nodes (14): can_fd_custom_handle_command(), can_fd_codec_fault_to_error(), can_fd_codec_float_to_q12(), can_fd_codec_pack_pid(), can_fd_codec_pack_protect(), can_fd_codec_pos_q7_to_rad(), can_fd_codec_q12_to_float(), can_fd_codec_read_u16_be() (+6 more)

### Community 76 - "CAN-FD 对齐应答"
Cohesion: 0.21
Nodes (12): can_fd_custom_calibration_event(), can_fd_custom_flush_reply(), can_fd_custom_queue_reply(), can_fd_reply_speed_limits(), can_fd_amp_to_ma(), can_fd_rad_to_urad(), can_fd_write_i32_be(), reply_align() (+4 more)

### Community 77 - "CMSIS 向量类型"
Cohesion: 0.12
Nodes (6): _any32x2_t, f, i, _any32x4_t, f, i

### Community 78 - "ARMv8 PMU"
Cohesion: 0.23
Nodes (14): ARM_PMU_CNTR_Disable(), ARM_PMU_CNTR_Enable(), ARM_PMU_CNTR_Increment(), ARM_PMU_CYCCNT_Reset(), ARM_PMU_Disable(), ARM_PMU_Enable(), ARM_PMU_EVCNTR_ALL_Reset(), ARM_PMU_Get_CCNTR() (+6 more)

### Community 79 - "对齐活动安全桩"
Cohesion: 0.12
Nodes (14): cal_alignment_active(), cal_alignment_begin(), cal_alignment_on_disarm(), cal_alignment_step(), foc_ident_active(), foc_ident_begin(), foc_ident_on_disarm(), foc_ident_run_isr() (+6 more)

### Community 80 - "PWM 同步采样窗口"
Cohesion: 0.16
Nodes (8): at32_foc_timing 时序契约, SimpleFOC 低侧采样, ST UM1052 三电阻采样, run_sampling_window_tests, AT32M416 定时器资料, 低侧制动等待自然更新, 峰值与谷底双更新, 预装载 Board 测试

### Community 81 - "ADC 通道初始化测试"
Cohesion: 0.24
Nodes (11): adc_channel_select_type, adc_sampletime_select_type, adc_ordinary_channel_set(), adc_preempt_channel_set(), adc_sampletime_set(), adc_voltage_monitor_single_channel_select(), reference_adc_ordinary_channel_set(), reference_adc_preempt_channel_set() (+3 more)

### Community 82 - "系统时钟切换"
Cohesion: 0.18
Nodes (13): system_core_clock_update(), crm_ahb_div_type, crm_apb3_div_type, crm_clock_source_type, crm_sclk_type, crm_ahb_div_set(), crm_apb3_div_set(), crm_auto_step_mode_enable() (+5 more)

### Community 83 - "ADC 外设初始化"
Cohesion: 0.21
Nodes (15): adc_base_config_type, adc_resolution_type, adc_base_config(), adc_base_default_para_init(), adc_calibration_init(), adc_calibration_init_status_get(), adc_calibration_start(), adc_calibration_status_get() (+7 more)

### Community 84 - "扫频协议处理"
Cohesion: 0.21
Nodes (11): foc_sweep_status(), read16(), sweep_protocol_handle(), sweep_protocol_recording(), write16(), write32(), write_float(), sweep_record_enabled() (+3 more)

### Community 85 - "扫频记录调度"
Cohesion: 0.25
Nodes (12): sweep_protocol_poll(), sweep_protocol_report_interval(), sweep_record_begin(), sweep_record_dropped(), sweep_record_end(), sweep_record_poll(), sweep_record_push(), sweep_record_submitted() (+4 more)

### Community 87 - "CAN-FD 控制协议"
Cohesion: 0.19
Nodes (12): 0xB5/0xB6 软硬限速, 0xB8 调试流配置, 0xB9/0xBA/0xBB 调试推送, 扩展协议帧约定, 调试 payload v1–v4, 0x39 异常复位, V2 control_mode_t 线值, 三环 PID Q12 (+4 more)

### Community 88 - "半精度向量数学"
Cohesion: 0.35
Nodes (10): float16x8_t arm_vec_exponent_f16(), float16x8_t vexpq_f16(), float16x8_t vlogq_f16(), float16x8_t vtaylor_polyq_f16(), vdiv_f16(), vpowq_f16(), vrecip_f16(), vrecip_hiprec_f16() (+2 more)

### Community 89 - "Ud 电角对齐流程"
Cohesion: 0.35
Nodes (10): Ud单点电角对齐流程, CAN 0xAB电角对齐应答, ALIGN_ELECTRICAL_ANGLE_RAD, CAL_ELEC_ALIGN_UD, cal_lock_sample, cal_method_ud, cal_ud_sweep, ALIGN_ELECTRICAL_VOLTAGE_D_V (+2 more)

### Community 90 - "电角实时验证"
Cohesion: 0.21
Nodes (10): 0xB1验证命令, 0xB2曲线样本, 九锁定点扫角, 电角对齐实时验证, 电机轴机械位移, 对齐验证门限, 实时验证曲线图, GUI时间完整性 (+2 more)

### Community 91 - "零偏 ADC 测试"
Cohesion: 0.17
Nodes (4): adc_flag_clear(), adc_flag_get(), adc_interrupt_enable(), board_get_phase_current()

### Community 92 - "扫频停止集成"
Cohesion: 0.47
Nodes (11): foc_sweep_stop(), aborted(), capture_integration(), chirp_integration(), main(), motion_diagnostics(), reset_motor(), start() (+3 more)

### Community 93 - "辨识准备安全桩"
Cohesion: 0.18
Nodes (6): cal_alignment_prepare(), cal_verification_prepare(), foc_ident_prepare(), foc_pid_calc(), foc_pid_clear(), pwm_hw_stop()

### Community 94 - "电流环中断入口"
Cohesion: 0.22
Nodes (8): board_current_loop_irq_handler(), board_current_loop_stop(), board_fault_emergency_stop(), board_fault_emergency_stop_hw(), board_invoke_current_loop(), board_current_loop_irq_handler(), board_current_loop_irq_handler(), HAL_ADCEx_InjectedConvCpltCallback()

### Community 95 - "啮合步进仿真图"
Cohesion: 0.36
Nodes (11): Bar chart: Engage check: ideal pi step vs measured (phase 3), d_ideal=3.142 (pass), d_meas=0.036 (fail), elec angle [rad], normalize(raw), Alignment simulation engage check, phase 3, raw (unnorm), theta_open lock: raw (unnorm) 7.51 rad, normalize(raw) 1.23 rad (+3 more)

### Community 96 - "零偏样本同步"
Cohesion: 0.22
Nodes (5): MP6540 低侧 SO 电流, 128 次丢弃与 65536 次平均, 校准等待超时, run_offset_calibration_tests, STM32/GD32 校准未实现

### Community 97 - "三环调试流"
Cohesion: 0.27
Nodes (8): 0x7E分发确认, 0xB8调试流订阅, MotorTune示波器, 位置环, 电流环, 0xB9/0xBA/0xBB调试数据帧, 速度环, CST的B9原始给定

### Community 98 - "硬件与对齐实现"
Cohesion: 0.22
Nodes (10): cal_verify_electrical, foc_calibration Ud主逻辑, PARAMETER_IDENTIFICATION现行说明, Ud对齐同步实现记录, 默认对齐方法UQ, AT32M416KBU7-4, KTH7111, MP2456GJ-Z (+2 more)

### Community 99 - "对齐失败回滚"
Cohesion: 0.20
Nodes (7): 自动offset 2.80, raw电角重复归一化, 对齐仿真图, 电流极性方向翻转, 对齐错误码, Ud停用电流极性探针, Ud与Uq对齐角

### Community 100 - "DSP 内存读写"
Cohesion: 0.40
Nodes (5): read_q15x2(), read_q7x4(), write_q15x2(), write_q15x2_ia(), write_q7x4_ia()

### Community 101 - "CAN-FD 发送轮询"
Cohesion: 0.24
Nodes (10): comm_tx_ready(), can_fd_custom_poll(), can_fd_custom_send_frame(), can_fd_debug_poll(), can_fd_debug_send(), can_fd_debug_us_u16(), can_fd_codec_pad_canfd_len(), can_fd_custom_send_frame() (+2 more)

### Community 102 - "控制节拍边界"
Cohesion: 0.33
Nodes (9): mc_enable(), check_outer_ticks(), check_sense_fields(), control_tick(), dwt_get_ticks(), expected(), foreground_boundary(), main() (+1 more)

### Community 103 - "对齐偏移对比图"
Cohesion: 0.42
Nodes (9): FOC Ud align: offset 2.80 vs 3.19, Auto offset 2.800 rad, d/q coupling hint, Full-turn theta_elec sawtooth, Lock-point |theta_elec - theta_open| vs theta_elec_offset, Unannotated lock error at manual offset 3.193, Manual offset 3.193 rad, Six theta_elec wraps per mechanical turn (+1 more)

### Community 104 - "控制模式执行者"
Cohesion: 0.31
Nodes (4): control_mode_executor, 四种已实现运行模式, run_control_mode_tests, FOC_SWEEP_ENABLED

### Community 105 - "IAP 与辨识命令"
Cohesion: 0.31
Nodes (9): 0x7E 单播分发确认, 16 槽专用应答队列, 0x7E 与 16 槽应答队列, ASIX 镜像头, IAP 升级流程, IAP 状态与错误码, 应用映像与 ASIX 包, 辨识命令 0xC0/0xC1/0xC2 (+1 more)

### Community 106 - "CST 与转矩模式"
Cohesion: 0.28
Nodes (8): CAN-FD扩展协议, PID参数读写, 三环PID调试, CTRL_MODE_CST, 0x03 Iq给定, CTRL_MODE_TORQUE, CST实现模块, CST使能顺序

### Community 107 - "CAN-FD 接收匹配"
Cohesion: 0.22
Nodes (7): can_fd_custom_id_match(), can_fd_custom_on_rx(), can_fd_custom_reply(), can_fd_custom_reply_pid(), can_fd_debug_clock(), can_fd_iap_is_active(), IAP_IsActive()

### Community 108 - "速度环积分上限"
Cohesion: 0.32
Nodes (5): DEF_I_LIMIT_FACTOR, motor_config_set_defaults, run_pid_integral_tests, 位置环积分上限, 速度环积分上限

### Community 109 - "电角对齐命令"
Cohesion: 0.32
Nodes (8): 0xB1 电角验证, 0xB2 电角采样推送, 0x53 电机本体参数, 0xAB 电角度对齐, 0xAB 延迟终态与诊断, FSM 调度电角对齐, HFI 电角对齐, 异步电角验证

### Community 110 - "软硬限速"
Cohesion: 0.36
Nodes (7): B5限速读取, B6限速设置, speed_limit_math, motor_fault_check_shaft_speed, 电机轴硬限速, 电流模式软限速, 输出轴RPM换算

### Community 111 - "唤醒中途撤力"
Cohesion: 0.25
Nodes (6): disarm_during_wake(), foc_current(), foc_sweep_run_isr(), motor_disarm(), motor_runtime(), motor_shutdown()

### Community 113 - "使能与模式应答"
Cohesion: 0.38
Nodes (6): CAN 0x41 模式应答, mc_set_ctrl_mode, 模式设置 error_t, 0x40 使能, 0x41 控制模式, KTH71 校准会话

### Community 114 - "离线参数辨识"
Cohesion: 0.38
Nodes (6): 0x4D 保存设置, Ld/Lq 交流注入, Rs 直流辨识, 永磁磁链辨识, 离线 Rs/Ld/Lq/磁链辨识, 辨识默认参数与显式应用

### Community 115 - "正反扫角对齐"
Cohesion: 0.33
Nodes (5): SimpleFOC对齐参考, 电角对齐回归, 正反扫角判方向, 电角与offset公式, 关节端速度单位

### Community 116 - "电压限幅缺口"
Cohesion: 0.33
Nodes (4): C01/C02 抗饱和缺口, Microchip PMSM dq 电压方程, pwm_hw_max_duty, S02 未纳入的 C01 与 S03

### Community 117 - "CAN 接收 FIFO"
Cohesion: 0.33
Nodes (3): AT32M412/416 数据手册, AT32 六级接收 FIFO, B5 与使能验收

### Community 118 - "ADC 公共初始化"
Cohesion: 0.40
Nodes (5): adc_common_config_type, adc_common_config(), adc_common_default_para_init(), adc_reset(), wk_adc_common_init()

### Community 119 - "CAN 滤波器"
Cohesion: 0.40
Nodes (6): can_filter_config_type, can_filter_type, can_filter_default_para_init(), can_filter_enable(), can_filter_set(), can_port_filter_exact_std()

### Community 120 - "定时器输入捕获"
Cohesion: 0.40
Nodes (6): tmr_channel_input_divider_type, tmr_input_config_type, tmr_input_channel_divider_set(), tmr_input_channel_init(), tmr_input_default_para_init(), tmr_pwm_input_config()

### Community 122 - "ArmClang 打包读写"
Cohesion: 0.40
Nodes (4): T_UINT16_READ(), T_UINT16_WRITE(), T_UINT32_READ(), T_UINT32_WRITE()

### Community 123 - "GCC 打包读写"
Cohesion: 0.40
Nodes (4): T_UINT16_READ(), T_UINT16_WRITE(), T_UINT32_READ(), T_UINT32_WRITE()

### Community 124 - "GCC 符号扩展旋转"
Cohesion: 0.40
Nodes (5): __ROR(), __SXTAB16(), __SXTAB16_RORn(), __SXTB16(), __SXTB16_RORn()

### Community 125 - "定时器外部时钟"
Cohesion: 0.80
Nodes (5): tmr_external_signal_divider_type, tmr_external_signal_polarity_type, tmr_external_clock_config(), tmr_external_clock_mode1_config(), tmr_external_clock_mode2_config()

### Community 126 - "定时器输出通道"
Cohesion: 0.40
Nodes (5): tmr_output_config_type, tmr_output_channel_config(), tmr_output_default_para_init(), tmr_output_field_set(), reference_tmr_output_channel_config()

### Community 127 - "相电流校准读数"
Cohesion: 0.50
Nodes (4): adc_flag_get(), board_get_phase_current(), board_time_us(), current_hw_calibration_read()

### Community 128 - "电流采样硬件说明"
Cohesion: 0.40
Nodes (4): MP6540GU-Z, 采样RC低通, TIM1 PWM与ADC触发, 电流采样电路图

### Community 130 - "CAN 时钟选择"
Cohesion: 0.67
Nodes (4): crm_can_clock_source_type, crm_can_type, crm_can_clock_get(), crm_can_clock_select()

### Community 131 - "HICK 时钟分频"
Cohesion: 0.50
Nodes (4): crm_hick_sclk_div_type, crm_hick_sclk_frequency_type, crm_hick_sclk_div_set(), crm_hick_sclk_frequency_select()

### Community 132 - "外设时钟使能"
Cohesion: 0.50
Nodes (3): crm_periph_clock_type, crm_periph_clock_enable(), wk_periph_clock_config()

### Community 133 - "PLL 时钟配置"
Cohesion: 0.50
Nodes (4): crm_pll_clock_source_type, crm_pll_fr_type, crm_pll_config(), crm_pll_parameter_calculate()

### Community 134 - "CAN 接收中断"
Cohesion: 0.67
Nodes (4): can_flag_clear(), can_interrupt_flag_get(), CAN1_ERR_IRQHandler(), CAN1_RX_IRQHandler()

### Community 135 - "采样耗时标记"
Cohesion: 0.50
Nodes (3): dwt_elapsed_us(), foc_sense_update(), foc_sense_update_timed()

### Community 136 - "刹车死区配置"
Cohesion: 0.67
Nodes (3): tmr_brkdt_config_type, tmr_brkdt_config(), tmr_brkdt_default_para_init()

## Ambiguous Edges - Review These
- `未实现控制模式拒绝` → `FOC_SWEEP_ENABLED`  [AMBIGUOUS]
  docs/PARAMETER_IDENTIFICATION.md · relation: conceptually_related_to
- `FOC_SWEEP_MAX保护边界` → `FOC_SWEEP_MAX_SPEED_RAD_S`  [AMBIGUOUS]
  docs/sweep-config.txt · relation: conceptually_related_to
- `完整Clarke变换` → `Run 18588 Iq尖峰`  [AMBIGUOUS]
  docs/current-sampling-review.txt · relation: conceptually_related_to
- `TMR1 CH4 TRGOUT采样触发` → `Run 18588 Iq尖峰`  [AMBIGUOUS]
  docs/current-sampling-review.txt · relation: conceptually_related_to
- `angle_normalize边界` → `Run 18588 Iq尖峰`  [AMBIGUOUS]
  docs/current-sampling-review.txt · relation: conceptually_related_to
- `binary32整数占空比比较` → `46微秒回调中止`  [AMBIGUOUS]
  docs/pwm-timeout-regression.txt · relation: conceptually_related_to
- `Ud对齐同步实现记录` → `KTH7111`  [AMBIGUOUS]
  docs/电角对齐问题排查与修复记录.md · relation: conceptually_related_to
- `Ud对齐同步实现记录` → `重建Ud扫角对齐`  [AMBIGUOUS]
  docs/电角对齐问题排查与修复记录.md · relation: conceptually_related_to
- `机械位移升过60°后接近回零` → `机械位移峰值精确值未标注`  [AMBIGUOUS]
  docs/align-verification-result.png · relation: leaves_unspecified
- `Lock-point |theta_elec - theta_open| vs theta_elec_offset` → `Unannotated lock error at manual offset 3.193`  [AMBIGUOUS]
  docs/align_simulation_offset.png · relation: conceptually_related_to
- `Manual offset 3.193 rad` → `Unannotated lock error at manual offset 3.193`  [AMBIGUOUS]
  docs/align_simulation_offset.png · relation: conceptually_related_to
- `最短角差 · 圆点为稳态验收点` → `误差图左侧偏低橙点`  [AMBIGUOUS]
  docs/verification-preview.png · relation: shows
- `稳态验收圆点` → `误差图左侧偏低橙点`  [AMBIGUOUS]
  docs/verification-preview.png · relation: may_belong_to
- `V_TERM` → `R_TERM`  [AMBIGUOUS]
  project/Doc/images/current_measurement_circuit.png · relation: conceptually_related_to
- `9,200` → `x1 matched elements`  [AMBIGUOUS]
  project/Doc/images/current_measurement_circuit.png · relation: conceptually_related_to
- `Matched network center node` → `Differential amplifier`  [AMBIGUOUS]
  project/Doc/images/current_measurement_circuit.png · relation: conceptually_related_to

## Knowledge Gaps
- **107 isolated node(s):** `f`, `i`, `f`, `i`, `f` (+102 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 696 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **17 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `confirm_state` connect `USART 串口驱动` to `ERTC 实时时钟`, `GPIO 与栅极驱动`, `外设时钟使能`, `Flash 与 IAP`, `Cortex-M4 与 MPU`, `I2C 驱动`, `CAN 控制器驱动`, `DMA 驱动`, `器件头与看门狗`, `SPI 与 I2S`, `定时器刹车驱动`, `外部中断与窗口看门狗`, `ADC 驱动核心`, `定时器 DMA 与编码器`, `KTH71 磁编 SPI`, `运放驱动`, `AT32 板级 PWM`, `采样窗口定时器`, `SCFG 系统配置`, `DAC 驱动`, `电源控制 PWC`, `定时器初始化`, `比较器驱动`, `CRM 时钟分频`, `CRM 时钟标志`, `系统时钟切换`, `ADC 外设初始化`, `CAN 滤波器`?**
  _High betweenness centrality (0.071) - this node is a cross-community bridge._
- **What connects `f`, `i`, `f` to the rest of the system?**
  _107 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `CMSIS GCC 内核内建` be split into smaller, more focused modules?**
  _Cohesion score 0.02984734563681932 - nodes in this community are weakly interconnected._
- **Why does `IRQn` connect `芯片中断号表` to `器件头与看门狗`?**
  _High betweenness centrality (0.041) - this node is a cross-community bridge._
- **Should `ArmClang LTM 内核内建` be split into smaller, more focused modules?**
  _Cohesion score 0.034182908545727135 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `未实现控制模式拒绝` and `FOC_SWEEP_ENABLED`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._
- **What is the exact relationship between `FOC_SWEEP_MAX保护边界` and `FOC_SWEEP_MAX_SPEED_RAD_S`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._