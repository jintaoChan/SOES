/*
 * Licensed under the GNU General Public License version 2 with exceptions. See
 * LICENSE file in the project root for full license information
 */

/** \file
 * \brief
 * ESC hardware layer functions for STM32G474 + LAN9252.
 *
 * This implementation keeps the SOES LAN9252 access logic and delegates
 * SPI/CS/locking to board callbacks provided via esc_cfg_t.user_arg.
 */

#include "esc.h"
#include "esc_hw.h"

#include <string.h>

#define BIT(x)                   (1U << (x))

#define ESC_CMD_SERIAL_WRITE     0x02
#define ESC_CMD_SERIAL_READ      0x03

#define ESC_CMD_BYTE_TEST_REG    0x0064
#define ESC_CMD_HW_CFG_REG       0x0074
#define ESC_RESET_CTRL_REG       0x01F8

#define ESC_BYTE_TEST_OK         0x87654321U
#define ESC_HW_CFG_READY         BIT(27)
#define ESC_RESET_CTRL_RST       BIT(6)

#define ESC_PRAM_RD_FIFO_REG     0x000
#define ESC_PRAM_WR_FIFO_REG     0x020
#define ESC_PRAM_RD_ADDR_LEN_REG 0x308
#define ESC_PRAM_RD_CMD_REG      0x30C
#define ESC_PRAM_WR_ADDR_LEN_REG 0x310
#define ESC_PRAM_WR_CMD_REG      0x314

#define ESC_PRAM_CMD_BUSY        BIT(31)
#define ESC_PRAM_CMD_ABORT       BIT(30)

#define ESC_PRAM_CMD_CNT(x)      (((x) >> 8) & 0x1F)
#define ESC_PRAM_CMD_AVAIL       BIT(0)

#define ESC_PRAM_SIZE(x)         ((x) << 16)
#define ESC_PRAM_ADDR(x)         ((x) << 0)

#define ESC_CSR_DATA_REG         0x300
#define ESC_CSR_CMD_REG          0x304

#define ESC_CSR_CMD_BUSY         BIT(31)
#define ESC_CSR_CMD_READ         (BIT(31) | BIT(30))
#define ESC_CSR_CMD_WRITE        BIT(31)
#define ESC_CSR_CMD_SIZE(x)      ((x) << 16)

static const lan9252_stm32_hw_if_t *hw_if;

static void hw_lock (void)
{
   if ((hw_if != NULL) && (hw_if->lock != NULL))
   {
      hw_if->lock();
   }
}

static void hw_unlock (void)
{
   if ((hw_if != NULL) && (hw_if->unlock != NULL))
   {
      hw_if->unlock();
   }
}

static void hw_delay_us (uint32_t us)
{
   if ((hw_if != NULL) && (hw_if->delay_us != NULL))
   {
      hw_if->delay_us(us);
   }
}

static int spi_transfer (const uint8_t *tx, uint8_t *rx, uint16_t len)
{
   if ((hw_if == NULL) || (hw_if->set_cs == NULL) || (hw_if->spi_txrx == NULL))
   {
      return -1;
   }

   hw_if->set_cs(true);
   (void)hw_if->spi_txrx(tx, rx, len);
   hw_if->set_cs(false);

   return 0;
}

/* LAN9252 single write */
static void lan9252_write_32 (uint16_t address, uint32_t val)
{
   uint8_t tx[7];

   tx[0] = ESC_CMD_SERIAL_WRITE;
   tx[1] = (uint8_t)((address >> 8) & 0xFF);
   tx[2] = (uint8_t)(address & 0xFF);
   tx[3] = (uint8_t)(val & 0xFF);
   tx[4] = (uint8_t)((val >> 8) & 0xFF);
   tx[5] = (uint8_t)((val >> 16) & 0xFF);
   tx[6] = (uint8_t)((val >> 24) & 0xFF);

   (void)spi_transfer(tx, NULL, (uint16_t)sizeof(tx));
}

/* LAN9252 single read */
static uint32_t lan9252_read_32 (uint16_t address)
{
   uint8_t tx[7] = {0};
   uint8_t rx[7] = {0};

   tx[0] = ESC_CMD_SERIAL_READ;
   tx[1] = (uint8_t)((address >> 8) & 0xFF);
   tx[2] = (uint8_t)(address & 0xFF);

   (void)spi_transfer(tx, rx, (uint16_t)sizeof(tx));

   return ((uint32_t)rx[6] << 24) |
          ((uint32_t)rx[5] << 16) |
          ((uint32_t)rx[4] << 8) |
          ((uint32_t)rx[3]);
}

/* ESC read CSR function */
static void ESC_read_csr (uint16_t address, void *buf, uint16_t len)
{
   uint32_t value;

   value = ESC_CSR_CMD_READ | ESC_CSR_CMD_SIZE(len) | address;
   lan9252_write_32(ESC_CSR_CMD_REG, value);

   do
   {
      value = lan9252_read_32(ESC_CSR_CMD_REG);
   } while ((value & ESC_CSR_CMD_BUSY) != 0U);

   value = lan9252_read_32(ESC_CSR_DATA_REG);
   memcpy(buf, (uint8_t *)&value, len);
}

/* ESC write CSR function */
static void ESC_write_csr (uint16_t address, void *buf, uint16_t len)
{
   uint32_t value = 0;

   memcpy((uint8_t *)&value, buf, len);
   lan9252_write_32(ESC_CSR_DATA_REG, value);

   value = ESC_CSR_CMD_WRITE | ESC_CSR_CMD_SIZE(len) | address;
   lan9252_write_32(ESC_CSR_CMD_REG, value);

   do
   {
      value = lan9252_read_32(ESC_CSR_CMD_REG);
   } while ((value & ESC_CSR_CMD_BUSY) != 0U);
}

/* ESC read process data ram function */
static void ESC_read_pram (uint16_t address, void *buf, uint16_t len)
{
   uint32_t value;
   uint8_t *temp_buf = (uint8_t *)buf;
   uint16_t byte_offset = 0;
   uint8_t first_byte_position;
   uint8_t temp_len;

   lan9252_write_32(ESC_PRAM_RD_CMD_REG, ESC_PRAM_CMD_ABORT);
   do
   {
      value = lan9252_read_32(ESC_PRAM_RD_CMD_REG);
   } while ((value & ESC_PRAM_CMD_BUSY) != 0U);

   value = ESC_PRAM_SIZE(len) | ESC_PRAM_ADDR(address);
   lan9252_write_32(ESC_PRAM_RD_ADDR_LEN_REG, value);
   lan9252_write_32(ESC_PRAM_RD_CMD_REG, ESC_PRAM_CMD_BUSY);

   first_byte_position = (uint8_t)(address & 0x03U);

   while (len > 0U)
   {
      do
      {
         value = lan9252_read_32(ESC_PRAM_RD_CMD_REG);
      } while (((value & ESC_PRAM_CMD_AVAIL) == 0U) || (ESC_PRAM_CMD_CNT(value) == 0U));

      value = lan9252_read_32(ESC_PRAM_RD_FIFO_REG);
      temp_len = (uint8_t)(((4U - first_byte_position) > len) ? len : (4U - first_byte_position));
      memcpy((temp_buf + byte_offset), ((uint8_t *)&value + first_byte_position), temp_len);

      len = (uint16_t)(len - temp_len);
      byte_offset = (uint16_t)(byte_offset + temp_len);
      first_byte_position = 0U;
   }
}

/* ESC write process data ram function */
static void ESC_write_pram (uint16_t address, void *buf, uint16_t len)
{
   uint32_t value;
   uint8_t *temp_buf = (uint8_t *)buf;
   uint16_t byte_offset = 0;
   uint8_t first_byte_position;
   uint8_t temp_len;

   lan9252_write_32(ESC_PRAM_WR_CMD_REG, ESC_PRAM_CMD_ABORT);
   do
   {
      value = lan9252_read_32(ESC_PRAM_WR_CMD_REG);
   } while ((value & ESC_PRAM_CMD_BUSY) != 0U);

   value = ESC_PRAM_SIZE(len) | ESC_PRAM_ADDR(address);
   lan9252_write_32(ESC_PRAM_WR_ADDR_LEN_REG, value);
   lan9252_write_32(ESC_PRAM_WR_CMD_REG, ESC_PRAM_CMD_BUSY);

   first_byte_position = (uint8_t)(address & 0x03U);

   while (len > 0U)
   {
      do
      {
         value = lan9252_read_32(ESC_PRAM_WR_CMD_REG);
      } while (((value & ESC_PRAM_CMD_AVAIL) == 0U) || (ESC_PRAM_CMD_CNT(value) == 0U));

      value = 0;
      temp_len = (uint8_t)(((4U - first_byte_position) > len) ? len : (4U - first_byte_position));
      memcpy(((uint8_t *)&value + first_byte_position), (temp_buf + byte_offset), temp_len);
      lan9252_write_32(ESC_PRAM_WR_FIFO_REG, value);

      len = (uint16_t)(len - temp_len);
      byte_offset = (uint16_t)(byte_offset + temp_len);
      first_byte_position = 0U;
   }
}

void ESC_read (uint16_t address, void *buf, uint16_t len)
{
   hw_lock();

   if (address >= 0x1000U)
   {
      ESC_read_pram(address, buf, len);
   }
   else
   {
      uint16_t size;
      uint8_t *temp_buf = (uint8_t *)buf;

      while (len > 0U)
      {
         size = (len > 4U) ? 4U : len;

         if ((address & BIT(0)) != 0U)
         {
            size = 1U;
         }
         else if ((address & BIT(1)) != 0U)
         {
            size = ((size & BIT(0)) != 0U) ? 1U : 2U;
         }
         else if (size == 3U)
         {
            size = 1U;
         }

         ESC_read_csr(address, temp_buf, size);
         len = (uint16_t)(len - size);
         temp_buf += size;
         address = (uint16_t)(address + size);
      }
   }

   ESC_read_csr(ESCREG_ALEVENT, (void *)&ESCvar.ALevent, sizeof(ESCvar.ALevent));
   ESCvar.ALevent = etohs(ESCvar.ALevent);

   hw_unlock();
}

void ESC_write (uint16_t address, void *buf, uint16_t len)
{
   hw_lock();

   if (address >= 0x1000U)
   {
      ESC_write_pram(address, buf, len);
   }
   else
   {
      uint16_t size;
      uint8_t *temp_buf = (uint8_t *)buf;

      while (len > 0U)
      {
         size = (len > 4U) ? 4U : len;

         if ((address & BIT(0)) != 0U)
         {
            size = 1U;
         }
         else if ((address & BIT(1)) != 0U)
         {
            size = ((size & BIT(0)) != 0U) ? 1U : 2U;
         }
         else if (size == 3U)
         {
            size = 1U;
         }

         ESC_write_csr(address, temp_buf, size);
         len = (uint16_t)(len - size);
         temp_buf += size;
         address = (uint16_t)(address + size);
      }
   }

   ESC_read_csr(ESCREG_ALEVENT, (void *)&ESCvar.ALevent, sizeof(ESCvar.ALevent));
   ESCvar.ALevent = etohs(ESCvar.ALevent);

   hw_unlock();
}

void ESC_reset (void)
{
   hw_lock();
   lan9252_write_32(ESC_RESET_CTRL_REG, ESC_RESET_CTRL_RST);
   hw_unlock();
}

void ESC_init (const esc_cfg_t *config)
{
   uint32_t timeout;
   uint32_t value;

   hw_if = (const lan9252_stm32_hw_if_t *)config->user_arg;

   hw_lock();

   /* Reset EtherCAT core. */
   lan9252_write_32(ESC_RESET_CTRL_REG, ESC_RESET_CTRL_RST);

   timeout = 20000U;
   do
   {
      value = lan9252_read_32(ESC_RESET_CTRL_REG);
      if ((value & ESC_RESET_CTRL_RST) == 0U)
      {
         break;
      }
      hw_delay_us(1U);
      timeout--;
   } while (timeout > 0U);

   /* Wait until hardware is ready. */
   timeout = 50000U;
   do
   {
      value = lan9252_read_32(ESC_CMD_HW_CFG_REG);
      if ((value & ESC_HW_CFG_READY) != 0U)
      {
         break;
      }
      hw_delay_us(1U);
      timeout--;
   } while (timeout > 0U);

   /* Optional sanity read. */
   (void)lan9252_read_32(ESC_CMD_BYTE_TEST_REG);

   hw_unlock();
}

void ESC_interrupt_enable (uint32_t mask)
{
   (void)mask;
}

void ESC_interrupt_disable (uint32_t mask)
{
   (void)mask;
}
