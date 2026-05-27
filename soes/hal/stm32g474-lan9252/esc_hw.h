/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * LICENSE file in the project root for full license information
 */

/** \file
 * \brief
 * ESC hardware specific definitions for STM32G474 + LAN9252.
 */

#ifndef __esc_hw__
#define __esc_hw__

#include <stdint.h>
#include <stdbool.h>

/*
 * Board support callbacks expected by this HAL.
 * Pass a pointer to this struct in esc_cfg_t.user_arg before calling ecat_slv_init().
 */
typedef struct lan9252_stm32_hw_if
{
   /* Assert chip select when selected=true, deassert when selected=false. */
   void (*set_cs) (bool selected);

   /*
    * Full-duplex SPI transfer while CS is already asserted.
    * Returns 0 on success.
    */
   int (*spi_txrx) (const uint8_t *tx, uint8_t *rx, uint16_t len);

   /* Optional microsecond delay callback. */
   void (*delay_us) (uint32_t us);

   /* Optional lock callbacks for multi-context usage. */
   void (*lock) (void);
   void (*unlock) (void);
} lan9252_stm32_hw_if_t;

void ESC_interrupt_enable (uint32_t mask);
void ESC_interrupt_disable (uint32_t mask);

#endif
