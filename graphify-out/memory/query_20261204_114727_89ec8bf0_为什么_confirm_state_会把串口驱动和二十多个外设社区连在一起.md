---
type: "query"
date: "2026-12-04T11:47:27.682879+00:00"
question: "为什么 confirm_state 会把串口驱动和二十多个外设社区连在一起？"
contributor: "graphify"
outcome: "useful"
source_nodes: ["confirm_state", "usart_enable()", "adc_enable()", "i2c_enable()", "can_filter_enable()"]
---

# Q: 为什么 confirm_state 会把串口驱动和二十多个外设社区连在一起？

## Answer

Expanded from original query via vocab: [confirm, state, usart, driver, ertc, gpio, flash, dma, adc, tmr, can, spi]. confirm_state is a typedef enum {FALSE=0, TRUE=!FALSE} at libraries/cmsis/cm4/device_support/at32m412_416.h L306. All 147 edges are inbound EXTRACTED references from HAL enable/config functions (usart_enable, adc_enable, i2c_enable, can_filter_enable, and others) across 29 communities. It is clustered into USART 串口驱动 because at32m412_416_usart.c has the most references (21), not because it is a USART-specific bridge. Bypass: tests/init_support/at32m412_416.h redefines the same enum and has no edge to the hub.

## Outcome

- Signal: useful

## Source Nodes

- confirm_state
- usart_enable()
- adc_enable()
- i2c_enable()
- can_filter_enable()