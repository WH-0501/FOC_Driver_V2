/**
  **************************************************************************
  * @file     at32m412_416_tmr.c
  * @brief    contains all the functions for the tmr firmware library
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  *
  * The software Board Support Package (BSP) that is made available to
  * download from Artery official website is the copyrighted work of Artery.
  * Artery authorizes customers to use, copy, and distribute the BSP
  * software and its related documentation for the purpose of design and
  * development in conjunction with Artery microcontrollers. Use of the
  * software is governed by this copyright notice and the following disclaimer.
  *
  * THIS SOFTWARE IS PROVIDED ON "AS IS" BASIS WITHOUT WARRANTIES,
  * GUARANTEES OR REPRESENTATIONS OF ANY KIND. ARTERY EXPRESSLY DISCLAIMS,
  * TO THE FULLEST EXTENT PERMITTED BY LAW, ALL EXPRESS, IMPLIED OR
  * STATUTORY OR OTHER WARRANTIES, GUARANTEES OR REPRESENTATIONS,
  * INCLUDING BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY,
  * FITNESS FOR A PARTICULAR PURPOSE, OR NON-INFRINGEMENT.
  *
  **************************************************************************
  */

#include "at32m412_416_tmr.h"
void reference_tmr_output_channel_config(tmr_type *tmr_x, tmr_channel_select_type tmr_channel, \
                               tmr_output_config_type *tmr_output_struct)
{
  tmr_channel_select_type channel;
  uint8_t cxoctrl_bit2_0 = tmr_output_struct->oc_mode&7U;
  uint8_t cxoctrl_bit3 = tmr_output_struct->oc_mode>>3U;

  /* set channel output mode */
  channel = tmr_channel;

  switch(channel)
  {
    case TMR_SELECT_CHANNEL_1:
      tmr_x->cctrl_bit.c1en = FALSE;
      tmr_x->ctrl2_bit.c1ios = tmr_output_struct->oc_idle_state;
      tmr_x->ctrl2_bit.c1cios = tmr_output_struct->occ_idle_state;
      tmr_x->cm1_output_bit.c1c = FALSE;
      tmr_x->cm1_output_bit.c1octrl = cxoctrl_bit2_0;
      tmr_x->cm1_output_bit.c1octrl_3 = cxoctrl_bit3;    
      tmr_x->cctrl_bit.c1p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c1cp = tmr_output_struct->occ_polarity;
      tmr_x->cctrl_bit.c1en = tmr_output_struct->oc_output_state;
      tmr_x->cctrl_bit.c1cen = tmr_output_struct->occ_output_state;
      break;

    case TMR_SELECT_CHANNEL_2:
      tmr_x->cctrl_bit.c2en = FALSE;
      tmr_x->ctrl2_bit.c2ios = tmr_output_struct->oc_idle_state;
      tmr_x->ctrl2_bit.c2cios = tmr_output_struct->occ_idle_state;
      tmr_x->cm1_output_bit.c2c = FALSE;
      tmr_x->cm1_output_bit.c2octrl = cxoctrl_bit2_0;
      tmr_x->cm1_output_bit.c2octrl_3 = cxoctrl_bit3;
      tmr_x->cctrl_bit.c2p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c2cp = tmr_output_struct->occ_polarity;
      tmr_x->cctrl_bit.c2en = tmr_output_struct->oc_output_state;
      tmr_x->cctrl_bit.c2cen = tmr_output_struct->occ_output_state;
      break;

    case TMR_SELECT_CHANNEL_3:
      tmr_x->cctrl_bit.c3en = FALSE;
      tmr_x->ctrl2_bit.c3ios = tmr_output_struct->oc_idle_state;
      tmr_x->ctrl2_bit.c3cios = tmr_output_struct->occ_idle_state;
      tmr_x->cm2_output_bit.c3c = FALSE;
      tmr_x->cm2_output_bit.c3octrl = cxoctrl_bit2_0;
      tmr_x->cm2_output_bit.c3octrl_3 = cxoctrl_bit3;
      tmr_x->cctrl_bit.c3p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c3cp = tmr_output_struct->occ_polarity;
      tmr_x->cctrl_bit.c3en = tmr_output_struct->oc_output_state;
      tmr_x->cctrl_bit.c3cen = tmr_output_struct->occ_output_state;
      break;

    case TMR_SELECT_CHANNEL_4:
      tmr_x->cctrl_bit.c4en = FALSE;
      tmr_x->ctrl2_bit.c4ios = tmr_output_struct->oc_idle_state;
      tmr_x->cm2_output_bit.c4c = FALSE;
      tmr_x->cm2_output_bit.c4octrl = cxoctrl_bit2_0;
      tmr_x->cm2_output_bit.c4octrl_3 = cxoctrl_bit3;
      tmr_x->cctrl_bit.c4p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c4cp = tmr_output_struct->occ_polarity;
      tmr_x->cctrl_bit.c4en = tmr_output_struct->oc_output_state;
      tmr_x->cctrl_bit.c4cen = tmr_output_struct->occ_output_state;
      break;

    case TMR_SELECT_CHANNEL_5:
      tmr_x->ctrl2_bit.c5ios = tmr_output_struct->oc_idle_state;
      tmr_x->cm3_output_bit.c5octrl = cxoctrl_bit2_0;
      tmr_x->cm3_output_bit.c5octrl_3 = cxoctrl_bit3;
      tmr_x->cctrl_bit.c5p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c5en = tmr_output_struct->oc_output_state;
      break;

    case TMR_SELECT_CHANNEL_6:
      tmr_x->ctrl2_bit.c6ios = tmr_output_struct->oc_idle_state;
      tmr_x->cm3_output_bit.c6octrl = cxoctrl_bit2_0;
      tmr_x->cm3_output_bit.c6octrl_3 = cxoctrl_bit3;
      tmr_x->cctrl_bit.c6p = tmr_output_struct->oc_polarity;
      tmr_x->cctrl_bit.c6en = tmr_output_struct->oc_output_state;
      break;

    default:
      break;
  }
}